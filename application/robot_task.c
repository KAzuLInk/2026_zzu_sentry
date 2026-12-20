#include "robot_task.h"

#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include "robot.h"
#include "robot_def.h"
#include "usb_latency.h"
#include "ins_task.h"
#include "motor_task.h"
#include "daemon.h"
#include "buzzer.h"
#include "dmmotor.h"
#include "bsp_can.h"
#include "bsp_dwt.h"
#include "bsp_log.h"

// 每个线程只初始化一次，随后在执行和等待之间循环。
typedef enum
{
    APP_TASK_INIT,
    APP_TASK_RUN,
    APP_TASK_WAIT,
} AppTaskState_e;

typedef struct
{
    osThreadId     handle;      // RTOS 线程句柄
    AppTaskState_e state;       // 当前执行阶段
    float          elapsed_ms;  // 最近一次执行耗时，不含等待时间
} AppTaskRuntime_s;

// 在 Ozone 中展开 g_app_tasks 即可查看各线程的状态。
struct
{
    AppTaskRuntime_s ins;
    AppTaskRuntime_s motor;
    AppTaskRuntime_s daemon;
    AppTaskRuntime_s robot;
#if defined(VISION_USE_VCP) && (defined(GIMBAL_BOARD) || defined(ONE_BOARD))
    AppTaskRuntime_s usb_test;
#endif
} g_app_tasks;

typedef struct
{
    const char       *name;       // 日志名称
    void            (*init)(void);
    void            (*run)(void);
    uint32_t          delay_ms;   // 每次执行结束后的等待时间
    float             warn_ms;    // 单次执行的耗时告警阈值
    AppTaskRuntime_s *runtime;    // 每个线程独占一份运行记录
} AppTaskConfig_s;

static void InitIns(void)
{
    INS_Init();
}

static void RunDaemonCycle(void)
{
    DaemonTask();
    CANBusOffRecovery();
    BuzzerTask();
}

// 配置在整个调度期间有效，线程参数指向各自的配置。
static const AppTaskConfig_s ins_task = {
    .name     = "INS",
    .init     = InitIns,
    .run      = INS_Task,
    .delay_ms = 1,
    .warn_ms  = 1.0f,
    .runtime  = &g_app_tasks.ins,
};

static const AppTaskConfig_s motor_task = {
    .name     = "MOTOR",
    .init     = NULL,
    .run      = MotorControlTask,
    .delay_ms = 1,
    .warn_ms  = 1.0f,
    .runtime  = &g_app_tasks.motor,
};

static const AppTaskConfig_s daemon_task = {
    .name     = "Daemon",
    .init     = BuzzerInit,
    .run      = RunDaemonCycle,
    .delay_ms = 10,
    .warn_ms  = 10.0f,
    .runtime  = &g_app_tasks.daemon,
};

static const AppTaskConfig_s robot_task = {
    .name     = "ROBOT core",
    .init     = NULL,
    .run      = RobotTask,
    .delay_ms = 10,
    .warn_ms  = 5.0f,
    .runtime  = &g_app_tasks.robot,
};

#if defined(VISION_USE_VCP) && (defined(GIMBAL_BOARD) || defined(ONE_BOARD))
// 1 ms 只用于轮询开关与超时，往返时间在 USB 收发处用 DWT 计量。
static const AppTaskConfig_s usb_test_task = {
    .name     = "USB RTT",
    .init     = NULL,
    .run      = UsbLatencyTask,
    .delay_ms = 1,
    .warn_ms  = 1.0f,
    .runtime  = &g_app_tasks.usb_test,
};
#endif

static void InitTask(const AppTaskConfig_s *config)
{
    if (config->init != NULL)
    {
        config->init();
    }

    LOGINFO("[freeRTOS] %s Task Start", config->name);
}

static void RunTaskCycle(const AppTaskConfig_s *config)
{
    AppTaskRuntime_s *runtime = config->runtime;
    float             start_ms = DWT_GetTimeline_ms();

    config->run();

    runtime->elapsed_ms = DWT_GetTimeline_ms() - start_ms;
    if (runtime->elapsed_ms > config->warn_ms)
    {
        LOGERROR("[freeRTOS] %s Task is being DELAY! dt = [%f]", config->name, &runtime->elapsed_ms);
    }
}

static void StartPeriodicTask(void const *argument)
{
    const AppTaskConfig_s *config  = argument;
    AppTaskRuntime_s      *runtime = config->runtime;

    runtime->state = APP_TASK_INIT;
    for (;;)
    {
        switch (runtime->state)
        {
        case APP_TASK_INIT:
            InitTask(config);
            runtime->state = APP_TASK_RUN;
            break;

        case APP_TASK_RUN:
            RunTaskCycle(config);
            runtime->state = APP_TASK_WAIT;
            break;

        case APP_TASK_WAIT:
            osDelay(config->delay_ms);
            runtime->state = APP_TASK_RUN;
            break;
        }
    }
}

void OSTaskInit(void)
{
    osThreadDef(instask,    StartPeriodicTask, osPriorityAboveNormal, 0, 1024);
    osThreadDef(motortask,  StartPeriodicTask, osPriorityNormal,      0, 512);
    osThreadDef(daemontask, StartPeriodicTask, osPriorityNormal,      0, 128);
    osThreadDef(robottask,  StartPeriodicTask, osPriorityNormal,      0, 1024);

    g_app_tasks.ins.handle    = osThreadCreate(osThread(instask),    (void *)&ins_task);
    g_app_tasks.motor.handle  = osThreadCreate(osThread(motortask),  (void *)&motor_task);
    g_app_tasks.daemon.handle = osThreadCreate(osThread(daemontask), (void *)&daemon_task);
    g_app_tasks.robot.handle  = osThreadCreate(osThread(robottask),  (void *)&robot_task);

    DMMotorControlInit();

#if defined(VISION_USE_VCP) && (defined(GIMBAL_BOARD) || defined(ONE_BOARD))
    VisionSetEchoCallback(UsbLatencyOnEcho);
    osThreadDef(usbtest, StartPeriodicTask, osPriorityBelowNormal, 0, 256);
    g_app_tasks.usb_test.handle = osThreadCreate(osThread(usbtest), (void *)&usb_test_task);
#endif
}
