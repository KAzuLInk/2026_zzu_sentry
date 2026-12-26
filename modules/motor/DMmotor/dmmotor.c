#include "dmmotor.h"

#define PITCH_GRAVITY_COS_NM 1.04338105f
#define PITCH_GRAVITY_SIN_NM (-0.25224013f)
static inline float PitchGravityModel(float q_rad)
{
    return PITCH_GRAVITY_COS_NM * cosf(q_rad) + PITCH_GRAVITY_SIN_NM * sinf(q_rad);
}
/* ★★??是否允许??*电机自身**??flash 来持久化控制模式??
 *   达妙电机 flash 擦写寿命??1 万次；旧逻辑每次启动只要读回的模式与目标不一??
 *   就会"写寄存器 + 存flash"，长期下来会把电机写废（pitch 就是这种受害者）??
 *   默认 0 = **永不??*：电机模式用达妙上位机配一次并保存即可（本工程固定 POSVEL）??
 *   确实要改模式时：临时改成 1 ??烧录 ??改完再改??0*/
#ifndef DM_ALLOW_MODE_FLASH_WRITE
#define DM_ALLOW_MODE_FLASH_WRITE   0
#endif
#include "memory.h"
#include "general_def.h"
#include "sample_clock.h"
#include "user_lib.h"
#include "cmsis_os.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "SEGGER_RTT.h"
#include <math.h>
#include "pitch_test_trajectory.h"
// 当前仅pitch启用独立MIT保持测试；参数来自云台调试接口??
extern volatile float pitch_gravity_scale, pitch_mit_kp, pitch_mit_kd;
extern volatile float pitch_mit_command, pitch_gravity_ff;
extern volatile uint32_t pitch_mit_ramp_ms;
extern volatile float pitch_mit_hold_offset_rad;
extern volatile uint8_t pitch_mit_request;

volatile uint8_t pitch_trajectory_enable = 0; // 独立试验入口，必须与单次请求同时开??
volatile uint32_t pitch_trajectory_state = PITCH_TEST_IDLE;
volatile uint32_t pitch_trajectory_fault = 0;
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits);
static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor);

/* 只用于pitch局部往返。完成后持续保持，不沿用短脉冲的到期失能逻辑??
 * 请求撤销/故障仍失能，因此现场必须保留承接及断电能力??*/
static void DMMotorPitchTrajectory(DMMotorInstance *motor)
{
    static Pitch_Test_Trajectory_s trajectory;
    static uint32_t last_log, saturated_since;
    static float kp, kd, scale;
    uint32_t now = HAL_GetTick();
    uint8_t online = DaemonIsOnline(motor->motor_daemon);
    float q = motor->measure.position;
    float v = motor->measure.velocity;

    if (!pitch_trajectory_enable || !motor->mit.request)
    {
        DMMotorSetMode(DM_CMD_RESET_MODE, motor);
        motor->mit.arm = 0;
        motor->mit.test_state = 0;
        pitch_mit_command = 0.0f;
        pitch_gravity_ff = 0.0f;
        memset(&trajectory, 0, sizeof(trajectory));
        pitch_trajectory_state = PITCH_TEST_IDLE;
        return;
    }

    if (trajectory.state == PITCH_TEST_IDLE)
    {
        kp = pitch_mit_kp;
        kd = pitch_mit_kd;
        scale = pitch_gravity_scale;
        if (!online || !motor->rx_count || motor->native_mode != DM_NATIVE_MODE_MIT ||
            !isfinite(kp) || kp < 0.0f || kp > 60.0f ||
            !isfinite(kd) || kd < 0.0f || kd > 2.0f ||
            !isfinite(scale) || scale < 0.0f || scale > 1.0f ||
            !PitchTestStart(&trajectory, q, v, now))
        {
            trajectory.state = PITCH_TEST_FAULT;
            pitch_trajectory_fault = 1;
        }
        else
        {
            pitch_trajectory_fault = 0;
            saturated_since = 0;
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            motor->mit.arm = 1;
            motor->mit.test_state = 1;
        }
    }

    if (now - motor->mit.update_tick > 50 || now - motor->last_rx_tick > 20 ||
        motor->measure.state > 1 || motor->posvel.stop_flag == MOTOR_STOP ||
        motor->measure.T_Mos > 65.0f || motor->measure.T_Rotor > 65.0f)
    {
        trajectory.state = PITCH_TEST_FAULT;
        pitch_trajectory_fault = 2;
    }
    PitchTestUpdate(&trajectory, q, v, online, now);
    if (trajectory.state == PITCH_TEST_FAULT && !pitch_trajectory_fault)
        pitch_trajectory_fault = 3;

    float correction = kp * (trajectory.position_ref - q) + kd * (trajectory.velocity_ref - v);
    float gravity = scale * PitchGravityModel(q);
    float torque = (correction + gravity) * trajectory.activation_gain;
    if (!isfinite(torque) || fabsf(torque) >= 2.0f)
    {
        if (!saturated_since)
            saturated_since = now;
        if (!isfinite(torque) || now - saturated_since >= 200)
        {
            trajectory.state = PITCH_TEST_FAULT;
            pitch_trajectory_fault = 4;
        }
    }
    else
        saturated_since = 0;

    pitch_trajectory_state = trajectory.state;
    motor->mit.hold_ref = trajectory.position_ref;
    if (trajectory.state == PITCH_TEST_FAULT)
    {
        DMMotorSetMode(DM_CMD_RESET_MODE, motor);
        motor->mit.arm = 0;
        motor->mit.test_state = 3;
        pitch_mit_command = 0.0f;
        pitch_gravity_ff = 0.0f;
    }
    else
    {
        LIMIT_MIN_MAX(torque, -2.0f, 2.0f);
        uint16_t position = float_to_uint(0, -motor->p_max, motor->p_max, 16);
        uint16_t velocity = float_to_uint(0, -motor->v_max, motor->v_max, 12);
        uint16_t torque_encoded = float_to_uint(torque, -motor->t_max, motor->t_max, 12);
        uint8_t *buffer = motor->motor_can_instace->tx_buff;
        buffer[0] = position >> 8;
        buffer[1] = position;
        buffer[2] = velocity >> 4;
        buffer[3] = (velocity & 0x0f) << 4;
        buffer[4] = 0;
        buffer[5] = 0;
        buffer[6] = torque_encoded >> 8;
        buffer[7] = torque_encoded;
        if (!CANTransmit(motor->motor_can_instace, 1))
        {
            trajectory.state = PITCH_TEST_FAULT;
            pitch_trajectory_fault = 5;
            pitch_trajectory_state = PITCH_TEST_FAULT;
            motor->mit.arm = 0;
            DMMotorSetMode(DM_CMD_RESET_MODE, motor);
            torque = 0.0f;
        }
        pitch_mit_command = torque;
        pitch_gravity_ff = motor->mit.arm ? gravity * trajectory.activation_gain : 0.0f;
    }

    if (now - last_log >= 100)
    {
        SEGGER_RTT_printf(0, "PTRAJ,ms:%u,state:%u,fault:%u,q_mrad:%d,ref_mrad:%d,v_mrad_s:%d,cmd_mNm:%d,actual_mNm:%d\n",
            now, pitch_trajectory_state, pitch_trajectory_fault, (int)(q * 1000),
            (int)(trajectory.position_ref * 1000), (int)(v * 1000),
            (int)(pitch_mit_command * 1000), (int)(motor->measure.torque * 1000));
        last_log = now;
    }
}

/* daemon 判定掉线的次数（2026-11-11：配??只在重连时补发使??的诊断量*/
volatile uint32_t dm_lost_cnt = 0;

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
static osThreadId dm_task_handle[DM_MOTOR_CNT];
/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前??bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

/*
 * 写DM电机寄存??(手册 "写入参数" 章节)
 *
 * 帧格?? CAN ID = 0x7FF (广播)
 *   D[0] = CANID_L     电机CAN ID????
 *   D[1] = CANID_H     电机CAN ID????
 *   D[2] = 0x55        写命令标??
 *   D[3] = RID         寄存器地址 (??0x0A=控制模式, 0x23=波特??
 *   D[4:7] = value     4字节数据 (float或uint32, 小端)
 *
 * 写成功后电机会以相同格式回复一??MST_ID代替0x7FF)
 * 寄存器立即生效但掉电丢失, 需??xAA命令存入flash
 */
// 写uint32寄存??(如CTRL_MODE, MST_ID??
static void DMMotorWriteRegU32(DMMotorInstance *motor, uint8_t reg, uint32_t value)
{
    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x55;
    tx[3] = reg;
    tx[4] = (uint8_t)(value & 0xFF);
    tx[5] = (uint8_t)((value >> 8) & 0xFF);
    tx[6] = (uint8_t)((value >> 16) & 0xFF);
    tx[7] = (uint8_t)((value >> 24) & 0xFF);

    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);
    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

__attribute__((unused)) static void DMMotorWriteReg(DMMotorInstance *motor, uint8_t reg, float value)
{
    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x55;
    tx[3] = reg;
    memcpy(&tx[4], &value, 4);

    // 暂存原tx_buff和Identifier, ??x7FF发??
    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);

    // 恢复
    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

/*
 * 读电机寄存器 (手册 "读取参数" 章节)
 *
 * 请求?? CAN ID=0x7FF
 *   D[0:1] = 电机CAN ID
 *   D[2]   = 0x33 (读命??
 *   D[3]   = RID (寄存器地址)
 *
 * 响应?? CAN ID = MST_ID
 *   D[0] = ID|ERR<<4  D[1]=CANID_H  D[2]=0x33  D[3]=RID
 *   D[4:7] = 数据 (float或uint32, 小端)
 *
 * 注意: 响应帧格式与常规反馈帧不?? 当前DMMotorDecode不会处理??
 *       这里只发请求, 响应需要单独处理或通过上位机观??
 */
static void DMMotorReadReg(DMMotorInstance *motor, uint8_t reg)
{
    motor->reg_pending = 1;  // 标记等待响应
    motor->reg_addr    = reg;

    uint8_t tx[8];
    uint16_t can_id = motor->motor_can_instace->tx_id;
    tx[0] = (uint8_t)(can_id & 0xFF);
    tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
    tx[2] = 0x33;
    tx[3] = reg;
    memset(&tx[4], 0, 4);

    uint8_t  save_buff[8];
    uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
    memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
    memcpy(motor->motor_can_instace->tx_buff, tx, 8);

#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
    motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
    CANTransmit(motor->motor_can_instace, 1);

    memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
    motor->motor_can_instace->txconf.Identifier = save_id;
#else
    motor->motor_can_instace->txconf.StdId = save_id;
#endif
}

/*
 * 切换电机原生控制模式 (手册 "模式切换" + "存储参数")
 *
 * 流程:  读当前模????已是目标则跳??
 *        失能 ????x0A ??存flash ??读回确认 ??失败重试
 *        使能
 *
 * ★★??2026-11-11 改：**默认禁止写电??flash**
 *   达妙电机??flash 擦写寿命只有??**1 万次**，而这段代码每次启动只??
 *   "读回的模????目标模式"就会??写寄存器 + 存flash"这条??—??每天都在烧寿命??
 *   现在??DM_ALLOW_MODE_FLASH_WRITE 控制??
 *     = 0（默认）??*只读校验 + 发使??*，绝不写 flash??
 *                  电机模式请用达妙上位机配置一次即可（本工程固定用 POSVEL）??
 *     = 1        ：保留原来的完整切换流程（只有确实需要换模式时临时打开）??
 *   读回值会记进 dm_mode_readback / dm_mode_mismatch，方便确认电机里到底是什么模式??
 */
void DMMotorSwitchMode(DMMotorInstance *motor, uint8_t native_mode)
{
    uint32_t target = (uint32_t)native_mode; // CTRL_MODE是uint32寄存??

    // 1. 读当前模式寄存器, 已是目标模式则跳??(省一次flash写入)
    DMMotorReadReg(motor, 0x0A);
    for (uint16_t wait = 0; wait < 500; wait++)
    {
        if (motor->reg_pending == 0) break;
        osDelay(1);
    }
    if (motor->reg_pending == 0 && motor->reg_value.u32 == native_mode)
    {
        motor->cached_native_mode = native_mode;
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor); // 模式已正?? 但需要使??
        osDelay(1);
        return;
    }

    // 2. 失能
    DMMotorSetMode(DM_CMD_RESET_MODE, motor); // 0xFD
    osDelay(5);

    // 3. 写寄存器 + 存flash + 读回确认, 失败重试3??
    for (uint8_t retry = 0; retry < 3; retry++)
    {
        DMMotorWriteRegU32(motor, 0x0A, target); // CTRL_MODE是uint32寄存??
        osDelay(10);

#if DM_ALLOW_MODE_FLASH_WRITE
        // 存储到flash (0x7FF D[2]=0xAA D[3]=0x01)
        // ??只有 DM_ALLOW_MODE_FLASH_WRITE=1 才会执行：flash 寿命??1 万次??
        //   默认关闭，电机模式用达妙上位机配一次即可??
        {
            uint8_t tx[8];
            uint16_t can_id = motor->motor_can_instace->tx_id;
            tx[0] = (uint8_t)(can_id & 0xFF);
            tx[1] = (uint8_t)((can_id >> 8) & 0xFF);
            tx[2] = 0xAA; tx[3] = 0x01;
            memset(&tx[4], 0, 4);

            uint8_t  save_buff[8];
            uint32_t save_id = motor->motor_can_instace->txconf.Identifier;
            memcpy(save_buff, motor->motor_can_instace->tx_buff, 8);
            memcpy(motor->motor_can_instace->tx_buff, tx, 8);
#ifdef FDCAN
            motor->motor_can_instace->txconf.Identifier = 0x7FF;
#else
            motor->motor_can_instace->txconf.StdId = 0x7FF;
#endif
            CANTransmit(motor->motor_can_instace, 1);
            memcpy(motor->motor_can_instace->tx_buff, save_buff, 8);
#ifdef FDCAN
            motor->motor_can_instace->txconf.Identifier = save_id;
#else
            motor->motor_can_instace->txconf.StdId = save_id;
#endif
        }
        osDelay(50); // flash写入最??0ms, 留余??
#else
        /* DM_ALLOW_MODE_FLASH_WRITE == 0：不??flash??
         * 寄存器写??立即生效、掉电丢??，只在这次上电有效；
         * 电机模式请用达妙上位机配置并保存一次（本工程固??POSVEL）*/
        osDelay(5);
#endif

        // 读回确认
        DMMotorReadReg(motor, 0x0A);
        for (uint16_t wait = 0; wait < 100; wait++)
        {
            if (motor->reg_pending == 0) break;
            osDelay(1);
        }
        if (motor->reg_pending == 0 && motor->reg_value.u32 == native_mode)
            break; // 确认成功, 退出重??
    }

    // 4. 使能
    DMMotorSetMode(DM_CMD_MOTOR_MODE, motor); // 0xFC
    osDelay(5);

    motor->cached_native_mode = native_mode;
}

static void DMMotorDecode(CANInstance *motor_can)
{
    uint8_t *rxbuff = motor_can->rx_buff;
    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;

    // 寄存器响应帧拦截 (D[2]=0x33??0x55??0xAA?? 与反馈帧格式不同)
    // 反馈帧D[2]是POS[7:0], 概率上极少恰好等于这些命令字, 用pending标记区分
    if (motor->reg_pending && rxbuff[2] == 0x33 && rxbuff[3] == motor->reg_addr &&
        rxbuff[1] == (uint8_t)(motor_can->tx_id >> 8))
    {
        memcpy(&motor->reg_value.u32, &rxbuff[4], 4); // D[4:7] = 数据
        motor->reg_pending = 0;
        return; // 不更新measure, 避免污染电机状??
    }

    uint16_t tmp;
    DM_Motor_Measure_s *measure = &(motor->measure);
    motor->sample_us = SampleClockUs();
    uint32_t now_tick = HAL_GetTick();
    uint32_t gap = now_tick - motor->last_rx_tick;
    if (motor->rx_count && gap > motor->rx_max_gap_ms) motor->rx_max_gap_ms = gap;
    motor->last_rx_tick = now_tick;
    motor->rx_count++;
    measure->id = rxbuff[0] & 0x0f;
    measure->state = rxbuff[0] >> 4;
    if (motor_can->rx_len == 8 && measure->state > 1)
        motor->pending_errors |= (uint16_t)(1u << measure->state);

    DaemonReload(motor->motor_daemon);

    /* 反馈映射范围必须和电机寄存器 PMAX/VMAX/TMAX 一致??
     * 不同实例可能使用不同量程，不能固定按模块默认值解析??*/
    float p_max = motor->p_max > 0.0f ? motor->p_max : DM_P_MAX;
    float v_max = motor->v_max > 0.0f ? motor->v_max : DM_V_MAX;
    float t_max = motor->t_max > 0.0f ? motor->t_max : DM_T_MAX;

    measure->last_position = measure->position;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(tmp, -p_max, p_max, 16);

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, -v_max, v_max, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, -t_max, t_max, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
}

static void DMMotorLostCallback(void *motor_ptr)
{
    /* 2026-11-11：这里原来是空的??
     * daemon 喂狗超时（约 1 秒没有反馈）= 电机掉线/断电/线松了??
     * 现在??*置一个标??*，不做任何发送：等它重新回来再补使能??
     * 这样既不占用总线，也不需要周期性重发使能帧*/
    DMMotorInstance *motor = (DMMotorInstance *)motor_ptr;

    if (motor != 0)
    {
        motor->need_reenable = 1u;
        motor->lost_cnt++;
        dm_lost_cnt++;
    }
}
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    memset(motor, 0, sizeof(DMMotorInstance));

    /* CAN 注册后反馈中断即可到达，先放入电机默认映射范围，避免首帧按零量程解析??*/
    motor->p_max = DM_P_MAX;
    motor->v_max = DM_V_MAX;
    motor->t_max = DM_T_MAX;
    motor->kd_max = DM_KD_MAX;
    motor->kp_max = DM_KP_MAX;
    
    motor->motor_settings = config->controller_setting_init_config;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
        .name = "dm4310",
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    // 不在 Init 阶段发使能命令——会使电机进??MIT 模式，但此时还没有任务发控制帧，
    // 电机看门狗超时（~20ms）后会进??FAULT 状态，导致后续 Task 里的 0xFC 被拒绝??
    // 使能和归零统一??DMMotorTask 开头发送，紧跟 MIT 控制帧，消除空窗期??
    dm_motor_instance[idx++] = motor;
    return motor;
}

void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->posvel.pid_ref = ref;
}

void DMMotorEnable(DMMotorInstance *motor)
{
    motor->posvel.stop_flag = MOTOR_ENALBED;
}

void DMMotorStop(DMMotorInstance *motor)
{
    motor->posvel.stop_flag = MOTOR_STOP;
}

void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}


// 诊断计数????Ozone Watch 窗口查看
volatile uint32_t dm_diag_task_loop   = 0;
/* 阶段标记（临时诊断）：pitch(tx_id==2) 的任务走到了第几??
 *   0=没进任务 1=进了任务 2=清错误后 3=切模式后 4=即将进循??9=循环在跑 */
volatile uint32_t dm_pitch_stage = 0;
/* 定期重发使能的次数（自愈用）：如果这个数在涨但电机还是不动，说明问题不在使能??*/
volatile uint32_t dm_re_enable = 0;
/* 模式校验结果（不再写电机 flash 后，用它们确认电机实际模式）??
 *   dm_mode_readback = 读寄存器 0x0A 得到的控制模??
 *   dm_mode_mismatch = 0 表示与本工程期望一致；>0 = 不一致（??= 读回??+ 1*/
volatile uint32_t dm_mode_readback = 0;
volatile uint32_t dm_mode_mismatch = 0;
volatile uint32_t dm_pitch_enter = 0;
static void dm_mark(DMMotorInstance *m, uint32_t st)
{
    if (m != 0 && m->motor_can_instace != 0 && m->motor_can_instace->tx_id == 0x02u) {
        dm_pitch_stage = st;
    }
}  // 自增=Task 在运??
volatile uint32_t dm_diag_tx_ok       = 0;  // CANTransmit 返回 1 的次??
volatile uint32_t dm_diag_tx_fail     = 0;  // CANTransmit 返回 0 的次??
volatile uint32_t dm_diag_rx_cnt      = 0;  // 收到电机反馈的次??

// CAN帧诊????每次发送前更新, Ozone直接??
volatile uint32_t diag_can_id    = 0;  // 发送用的CAN ID
volatile uint32_t diag_tx_buf32[2];    // tx_buff[0..7] 拆成两个32??
volatile float    diag_pid_ref   = 0;  // 发给电机的??
volatile uint8_t  diag_native_mode = 0; // 当前native_mode

//@Todo: 目前只实现了力控，更多位控PID等请自行添加

/* POSVEL 原生位置速度模式: 梯形速度上限 rad/s (Ozone 实时可调, 目前??pitch ??POSVEL, ??.0) */
volatile float dm_posvel_vel_limit = 2.5f;

/* 先记录保护触发前的反馈；非有限值不参与统计，退出原因另行保留??*/
static void DMMotorMITRecordMotion(DMMotorInstance *motor)
{
    DM_MIT_Test_Stats_s *stats = &motor->mit.stats;
    float position = motor->measure.position;
    float velocity = motor->measure.velocity;

    if (isfinite(position))
    {
        stats->end_position = position;
        if (position < stats->min_position)
            stats->min_position = position;
        if (position > stats->max_position)
            stats->max_position = position;
    }
    if (isfinite(velocity) && fabsf(velocity) > stats->peak_speed)
        stats->peak_speed = fabsf(velocity);
}

/* 汇总在停止后每秒重复输出，避免关键时刻RTT缓冲区满导致结果丢失??*/
static void DMMotorMITPrintComparison(DMMotorInstance *motor)
{
    DM_MIT_Test_Stats_s *stats = &motor->mit.stats;
    float correction_mean = 0.0f;
    float measured_mean = 0.0f;

    if (stats->hold_samples)
    {
        correction_mean = stats->feedback_correction_sum / stats->hold_samples;
        measured_mean = stats->measured_torque_sum / stats->hold_samples;
    }
    SEGGER_RTT_printf(0, "MITCMP,test:%u,scale_permille:%d,state:%u,exit:%u,elapsed_ms:%u,start_mrad:%d,target_mrad:%d,end_mrad:%d,delta_mrad:%d,down_mrad:%d,up_mrad:%d,peak_mrad_s:%d,hold_n:%u,correction_mean_mNm:%d,actual_mean_mNm:%d\n",
        stats->test_id, (int)(stats->scale * 1000), motor->mit.test_state, motor->mit.exit_reason,
        motor->mit.tx_stop_tick - motor->mit.tx_start_tick,
        (int)(stats->start_position * 1000), (int)(stats->target_position * 1000),
        (int)(stats->end_position * 1000),
        (int)((stats->end_position - stats->start_position) * 1000),
        (int)((stats->start_position - stats->min_position) * 1000),
        (int)((stats->max_position - stats->start_position) * 1000),
        (int)(stats->peak_speed * 1000), stats->hold_samples,
        (int)(correction_mean * 1000), (int)(measured_mean * 1000));
}

void DMMotorTask(void const *argument)
{
    float  pid_ref, set;
    DMMotorInstance *motor = (DMMotorInstance *)argument;
    Motor_Control_Setting_s *setting = &motor->motor_settings;
    DMMotor_Send_s motor_send_mailbox;
    uint8_t tx_ret;
    uint32_t local_loop = 0, local_ok = 0, local_fail = 0, last_tick = HAL_GetTick();
    uint32_t max_loop_gap = 0, last_log = 0, last_recovery = 0;
    uint8_t last_online = 255, last_state = 255;
    uint8_t torque_was_armed = 0;
    uint8_t torque_request_consumed = 0; // 请求必须撤销一次，才允许下一次测??
    uint32_t torque_start_tick = 0;
    float torque_hold_position = 0.0f;
    uint32_t torque_samples=0, torque_elapsed=0;
    float torque_feedback_last=0.0f, torque_command_last=0.0f;
    uint32_t torque_duration_ms = 0, torque_ramp_ms = 0;
    float torque_scale = 0.0f, torque_kp = 0.0f, torque_kd = 0.0f;
    float torque_hold_offset = 0.0f;
    uint8_t comparison_ready = 0;
    uint8_t trajectory_selected = 0;
    uint8_t stopped = 0;  // 失能期间只发 0xFD，恢复时重新使能一次

    dm_mark(motor, 1u);          /* 阶段 1：任务已进入 */
    dm_diag_task_loop = 0;
    dm_diag_tx_ok = 0;
    dm_diag_tx_fail = 0;
    dm_diag_rx_cnt = 0;

    /*
     * 先设CAN ID: 原生模式所有命??使能/归零/清错??都需用模式对应的CAN ID
     *   电机靠ID??位匹?? ??位区分模??
     *   POSVEL??x102, VEL??x202, POSCUR??x302
     */
    if (motor->native_mode >= DM_NATIVE_MODE_POSVEL)
    {
#ifdef FDCAN
        motor->motor_can_instace->txconf.Identifier = 0x100 * (motor->native_mode - 1) + motor->motor_can_instace->tx_id;
#else
        motor->motor_can_instace->txconf.StdId = 0x100 * (motor->native_mode - 1) + motor->motor_can_instace->tx_id;
#endif
    }

    // 上电处于失能档时，不能先发送使能帧再等待应用任务纠正。
    if (motor->posvel.stop_flag == MOTOR_STOP || motor->mit.torque_control)
        goto dm_control_loop;
    // 清错??
    DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
    osDelay(1);
    dm_mark(motor, 2u);          /* stage 2: after clear-error */

    if (motor->native_mode >= DM_NATIVE_MODE_POSVEL)
    {
#if DM_ALLOW_MODE_FLASH_WRITE
        /* 允许写电??flash：走完整的模式切换（会存 flash，慎用）*/
        DMMotorSwitchMode(motor, motor->native_mode);
#else
        /* ??默认路径??*只读校验 + 发使??*，绝不写电机 flash（寿命约 1 万次）??
         *   读回电机里实际的控制模式，记进诊断量；不一致也不去改它??
         *   而是让使用者用达妙上位机配一次。这样每次上电只消耗一条读命令*/
        DMMotorReadReg(motor, 0x0A);
        for (uint16_t w = 0; w < 200; w++)
        {
            if (motor->reg_pending == 0) break;
            osDelay(1);
        }
        dm_mode_readback = motor->reg_value.u32;
        if ((motor->reg_pending == 0) && (motor->reg_value.u32 != (uint32_t)motor->native_mode))
        {
            dm_mode_mismatch = motor->reg_value.u32 + 1u;   /* >0 = 不一??*/
        }
        motor->cached_native_mode = motor->native_mode;
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);           /* 0xFC 只发使能 */
        osDelay(1);
#endif
    }
    else
    {
        DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
        osDelay(1);
    }

    dm_mark(motor, 3u);          /* 阶段 3：模式切??使能帧已??*/

    // 归零 (仅MIT模式需?? 原生模式使用绝对值编码器不需??
    // 已禁用：保留达妙内部编码器零点，启动时不再把电机当前位置写为零点??
    // if (motor->native_mode == 0)
    // {
    //     DMMotorCaliEncoder(motor);
    //     osDelay(1);
    // }

   
   
       if (motor->native_mode >= DM_NATIVE_MODE_POSVEL)
    {
        for (uint16_t w = 0; w < 500 && motor->motor_daemon->temp_count == 0; w++)
            osDelay(1);
        motor->posvel.pid_ref = motor->measure.position;
    }
   
   // 原生模式: 等第一帧反馈后, 把pid_ref设成当前真实位置, 避免上电猛转


dm_control_loop:
    dm_mark(motor, 4u);          /* stage 4: entering loop */
    while (1)
    {
        // MIT 全零数据帧对应负满量程前馈，不能用它代替协议失能帧。
        // 在重连、位置控制和测试分支之前拦截，失能期间持续查询反馈。
        if (motor->posvel.stop_flag == MOTOR_STOP)
        {
            DMMotorSetMode(DM_CMD_RESET_MODE, motor);
            motor->mit.arm     = 0;
            motor->mit.request = 0;
            torque_was_armed   = 0;
            stopped            = 1;
            osDelay(2);
            continue;
        }
        if (stopped)
        {
            if (!motor->mit.torque_control)
            {
                DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
                osDelay(1);
                if (motor->posvel.stop_flag == MOTOR_STOP)
                    continue;
                DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
                motor->need_reenable = 0;
            }
            stopped = 0;
        }

        dm_mark(motor, 9u);      /* stage 9: loop running */
        dm_diag_task_loop++;
        uint32_t now_tick = HAL_GetTick();
        uint32_t loop_gap = now_tick - last_tick;
        last_tick = now_tick;
        if (loop_gap > max_loop_gap) max_loop_gap = loop_gap;
        local_loop++;
        uint8_t online = DaemonIsOnline(motor->motor_daemon);
        if (now_tick-last_log >= 1000 || online != last_online || motor->measure.state != last_state)
        {
            FDCAN_ProtocolStatusTypeDef ps;
            FDCAN_ErrorCountersTypeDef ec;
            HAL_FDCAN_GetProtocolStatus(motor->motor_can_instace->can_handle, &ps);
            HAL_FDCAN_GetErrorCounters(motor->motor_can_instace->can_handle, &ec);
            SEGGER_RTT_printf(0,"DMSTAT,ms:%u,id:%u,mode:%u,txid:%u,on:%u,state:%u,rx:%u,age:%u,rxgap:%u,loopgap:%u,ok:%u,fail:%u,lost:%u,reen:%u,mos:%d,rotor:%d,bo:%u,tec:%u,rec:%u,lec:%u\n",
                now_tick,(unsigned)motor->motor_can_instace->tx_id,(unsigned)motor->native_mode,
                (unsigned)motor->motor_can_instace->txconf.Identifier,(unsigned)online,
                (unsigned)motor->measure.state,motor->rx_count,now_tick-motor->last_rx_tick,
                motor->rx_max_gap_ms,max_loop_gap,local_ok,local_fail,motor->lost_cnt,last_recovery,
                (int)motor->measure.T_Mos,(int)motor->measure.T_Rotor,(unsigned)ps.BusOff,
                (unsigned)ec.TxErrorCnt,(unsigned)ec.RxErrorCnt,(unsigned)ps.LastErrorCode);
            last_log=now_tick; last_online=online; last_state=motor->measure.state;
            if (motor->mit.torque_control && torque_samples)
                SEGGER_RTT_printf(0,"MITSUM,ms:%u,samples:%u,elapsed_ms:%u,last_cmd_mNm:%d,last_actual_mNm:%d,armed:%u,exit:%u,q_mrad:%d,v_mrad_s:%d\n",
                    now_tick,torque_samples,torque_elapsed,(int)(torque_command_last*1000),
                    (int)(torque_feedback_last*1000),(unsigned)motor->mit.arm,
                    motor->mit.exit_reason,(int)(motor->mit.exit_position*1000),(int)(motor->mit.exit_velocity*1000));
        }

        if (motor->mit.torque_control && comparison_ready && last_log == now_tick)
            DMMotorMITPrintComparison(motor);

        // 检查是否有电机反馈
        if (motor->motor_daemon->temp_count > 0)
            dm_diag_rx_cnt++;

        // 1Hz 诊断打印??026-11-11 扩展：把"电机实际模式 vs 代码期望模式"和发??ID 也打出来??
        //   因为 J-Link 直接读这些计数器会被 H7 ??D-Cache 挡住，读到旧值）
        if (0) // 旧的跨电机共享计数日志由 DMSTAT 取代
            SEGGER_RTT_printf(0, "DM loop:%u rx:%u tx_ok:%u tx_fail:%u | want_mode:%u readback:%u mismatch:%u canid:%u enabled(1=yes):%u reen:%u lost:%u\r\n",
                              dm_diag_task_loop, dm_diag_rx_cnt, dm_diag_tx_ok, dm_diag_tx_fail,
                              (uint32_t)motor->native_mode, dm_mode_readback, dm_mode_mismatch,
                              (uint32_t)diag_can_id, (uint32_t)motor->posvel.stop_flag, dm_re_enable, dm_lost_cnt);

        /* ★★??2026-11-11??*只在断线重连时补发使??*，不做周期性重发??
         *
         *  事件来源：DMMotorLostCallback（daemon ??1s 没收到反????掉线）置 need_reenable??
         *  补发条件：标志已??+ 反馈重新出现（temp_count > 0）??
         *  顺序：先清错误（FAULT 状态下 0xFC 会被拒）??再使能??
         *  补发完清标志，所以正常运行时这条路径一次都不会执行*/
        if (!motor->mit.torque_control && motor->need_reenable && (motor->motor_daemon->temp_count > 0))
        {
            DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
            osDelay(1);
            if (motor->posvel.stop_flag == MOTOR_STOP)
                continue;
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
            motor->need_reenable = 0u;
            dm_re_enable++;          /* 计数 = 重连补发次数（不是周期发送次数）*/
            last_recovery++;
            SEGGER_RTT_printf(0,"DMEVENT,ms:%u,id:%u,event:clear_enable,count:%u\n",HAL_GetTick(),(unsigned)motor->motor_can_instace->tx_id,last_recovery);
        }

        /* ??只针??pitch（tx_id == 0x02）的详细诊断：确??这台"电机到底有没有回传??
         *   LED 红灯说明它没进使能态，所以把回传??id/state/位置 ??将要发的 8 字节都打出来*/
        if ((motor->motor_can_instace->tx_id == 0x02u) && ((local_loop % 500u) == 0u))
        {
            SEGGER_RTT_printf(0, "PITCH id:%u state:%u pos:%d vel:%d tq:%d rxid:%u txid:%u buf:%02x%02x%02x%02x%02x%02x%02x%02x\r\n",
                              (uint32_t)motor->measure.id, (uint32_t)motor->measure.state,
                              (int32_t)(motor->measure.position * 1000.0f),
                              (int32_t)(motor->measure.velocity * 1000.0f),
                              (int32_t)(motor->measure.torque * 1000.0f),
                              (uint32_t)motor->motor_can_instace->rx_id,
                              (uint32_t)motor->motor_can_instace->tx_id,
                              motor->motor_can_instace->tx_buff[0], motor->motor_can_instace->tx_buff[1],
                              motor->motor_can_instace->tx_buff[2], motor->motor_can_instace->tx_buff[3],
                              motor->motor_can_instace->tx_buff[4], motor->motor_can_instace->tx_buff[5],
                              motor->motor_can_instace->tx_buff[6], motor->motor_can_instace->tx_buff[7]);
        }

        pid_ref = motor->posvel.pid_ref;

        set = pid_ref;
        if (setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            set *= -1;

        LIMIT_MIN_MAX(set, -motor->t_max, motor->t_max);

        /*
         * 原生位置速度模式 (手册CTRL_MODE=2, DM_NATIVE_MODE_POSVEL)
         *
         * 与MIT完全不同:
         *   - CAN ID = 0x100*(mode-1) + 电机ID
         *   - 帧格式是直存float, 不是位打??
         *     D[0:3] = p_des  目标位置 (float LE, rad)
         *     D[4:7] = v_des  速度限制 (float LE, rad/s), 梯形速度上限
         *   - 电机内部用自己的PID (寄存器KP_APR/KI_APR/KP_ASR/KI_ASR)
         *   - MCU只发目标, 不用Kp/Kd
         *
         * MIT模式(??:  扭矩=Kp*(pos_des-pos)+Kd*(vel_des-vel)+t_ff
         *                位打??字节, Kp=0被固件拒??
         * 原生模式(??:  固件自己跑位置速度双环, 干净稳定
         */
        if (motor->mit.torque_control)
        {
            if (pitch_trajectory_enable || trajectory_selected)
            {
                trajectory_selected = pitch_trajectory_enable;
                if (!trajectory_selected)
                {
                    pitch_mit_request = 0;
                    motor->mit.request = 0;
                    torque_request_consumed = 1;
                }
                DMMotorPitchTrajectory(motor);
                osDelay(2);
                continue;
            }
            if (!motor->mit.request)
                torque_request_consumed = 0;
            if (!torque_was_armed && (torque_request_consumed || !motor->mit.request))
            {
                DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                osDelay(2);
                continue;
            }
            uint32_t duration = torque_was_armed ? torque_duration_ms : motor->mit.duration_ms;
            uint32_t age = HAL_GetTick()-motor->mit.update_tick;
            uint32_t elapsed = HAL_GetTick()-torque_start_tick;
            if (torque_was_armed)
                DMMotorMITRecordMotion(motor);
            if (torque_was_armed && elapsed >= duration)
            {
                motor->mit.exit_reason=1;
                motor->mit.arm = 0;
                pitch_mit_command = 0.0f;
                pitch_gravity_ff = 0.0f;
                motor->mit.test_state = 2;
                comparison_ready = 1;
                torque_request_consumed = 1;
                motor->mit.tx_stop_tick = HAL_GetTick();
                DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                SEGGER_RTT_printf(0,"MITSTOP,ms:%u,elapsed:%u,age:%u,reason:%u\n",
                    motor->mit.tx_stop_tick,elapsed,age,(unsigned)motor->mit.exit_reason);
                torque_was_armed = 0;
                torque_elapsed = elapsed;
                osDelay(2);
                continue;
            }
            // 默认失能；不自动清错或重连恢复。先由操作者确认电机已是MIT模式??
            if (!motor->mit.request || !online || !motor->rx_count ||
                motor->measure.state > 1 || motor->posvel.stop_flag == MOTOR_STOP)
            {
                if (torque_was_armed)
                {
                    if (!motor->mit.exit_reason)
                        motor->mit.exit_reason = !online ? 3 :
                            motor->measure.state > 1 ? 4 : motor->posvel.stop_flag == MOTOR_STOP ? 5 : 2;
                    motor->mit.exit_position=motor->measure.position;
                    motor->mit.exit_velocity=motor->measure.velocity;
                    motor->mit.test_state = (motor->mit.exit_reason == 2) ? 0 : 3;
                    comparison_ready = 1;
                    motor->mit.tx_stop_tick = HAL_GetTick();
                    SEGGER_RTT_printf(0,"MITSTOP,ms:%u,elapsed:%u,age:%u,reason:%u\n",
                        motor->mit.tx_stop_tick,
                        torque_was_armed ? motor->mit.tx_stop_tick-torque_start_tick : torque_elapsed,
                        age,(unsigned)motor->mit.exit_reason);
                }
                if (torque_was_armed) torque_elapsed=HAL_GetTick()-torque_start_tick;
                motor->mit.arm = 0;
                torque_was_armed = 0;
                pitch_mit_command = 0.0f;
                pitch_gravity_ff = 0.0f;
                DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                osDelay(10);
                continue;
            }
            if (!torque_was_armed)
            {
                torque_request_consumed = 1;
                comparison_ready = 0;
                torque_scale = pitch_gravity_scale;
                torque_kp = pitch_mit_kp;
                torque_kd = pitch_mit_kd;
                torque_ramp_ms = pitch_mit_ramp_ms;
                torque_hold_offset = pitch_mit_hold_offset_rad;
                // 无效配置直接拒绝；不??00ms旧脉冲静默变成更长测试??
                if (!duration || duration > 2000 || torque_ramp_ms < 100 || torque_ramp_ms >= duration ||
                    !isfinite(torque_scale) || torque_scale < 0.0f || torque_scale > 1.0f ||
                    !isfinite(torque_kp) || torque_kp < 0.0f || torque_kp > 60.0f ||
                    !isfinite(torque_kd) || torque_kd < 0.0f || torque_kd > 2.0f ||
                    !isfinite(torque_hold_offset) || torque_hold_offset < 0.0f || torque_hold_offset > 0.02f)
                {
                    motor->mit.exit_reason = 7;
                    motor->mit.test_state = 3;
                    motor->mit.arm = 0;
                    DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                    SEGGER_RTT_WriteString(0, "MITREJECT,reason:invalid_ramp_or_parameters\n");
                    osDelay(2);
                    continue;
                }
                torque_duration_ms = duration;
                // 在使能前检查位置、速度和目标范围，拒绝在边界或运动中启动??
                if (!isfinite(motor->measure.position) || !isfinite(motor->measure.velocity) ||
                    motor->measure.position < -0.70f ||
                    motor->measure.position + torque_hold_offset > -0.03f ||
                    fabsf(motor->measure.velocity) > 0.5f)
                {
                    motor->mit.exit_reason = 7;
                    motor->mit.test_state = 3;
                    DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                    osDelay(2);
                    continue;
                }
                uint32_t test_id = motor->mit.stats.test_id + 1;
                memset(&motor->mit.stats, 0, sizeof(motor->mit.stats));
                motor->mit.stats.test_id = test_id;
                motor->mit.stats.scale = torque_scale;
                motor->mit.stats.start_position = motor->measure.position;
                motor->mit.stats.target_position = motor->measure.position + torque_hold_offset;
                motor->mit.stats.end_position = motor->measure.position;
                motor->mit.stats.min_position = motor->measure.position;
                motor->mit.stats.max_position = motor->measure.position;
                torque_start_tick = HAL_GetTick();
                torque_samples=0; torque_elapsed=0;
                motor->mit.exit_reason=0;
                motor->mit.test_state=1;
                torque_hold_position = motor->measure.position;
                motor->mit.hold_ref = torque_hold_position;
                motor->mit.tx_start_tick = torque_start_tick;
                DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
                torque_was_armed = 1;
                motor->mit.arm = 1;
                SEGGER_RTT_printf(0, "MITSTART,ms:%u,duration:%u,ramp_ms:%u,hold_mrad:%d\n",
                    torque_start_tick, duration, torque_ramp_ms, (int)(torque_hold_position * 1000));
            }
            // 独立固定位置保持，不读取应用目标，不接受扫点??
            float q = motor->measure.position, v = motor->measure.velocity;
            float scale = torque_scale, kp = torque_kp, kd = torque_kd;
            if (!isfinite(q) || !isfinite(v) || q < -0.70f || q > -0.03f ||
                !isfinite(scale) || scale < 0 || scale > 1 ||
                !isfinite(kp) || kp < 0 || kp > 60 ||
                !isfinite(kd) || kd < 0 || kd > 2 ||
                fabsf(q-torque_hold_position) > 0.08f || fabsf(v) > 0.5f)
            {
                motor->mit.exit_reason = fabsf(q-torque_hold_position)>0.08f || fabsf(v)>0.5f ? 6 : 7;
                motor->mit.exit_position=q;
                motor->mit.exit_velocity=v;
                torque_elapsed=HAL_GetTick()-torque_start_tick;
                motor->mit.arm=0;
                pitch_mit_command = 0.0f;
                pitch_gravity_ff = 0.0f;
                motor->mit.test_state=3;
                comparison_ready = 1;
                motor->mit.tx_stop_tick=HAL_GetTick();
                SEGGER_RTT_printf(0,"MITSTOP,ms:%u,elapsed:%u,age:%u,reason:%u\n",
                    motor->mit.tx_stop_tick,torque_elapsed,age,(unsigned)motor->mit.exit_reason);
                DMMotorSetMode(DM_CMD_RESET_MODE, motor);
                torque_was_armed=0;
                SEGGER_RTT_WriteString(0,"MITHOLD,ABORT_RANGE_OR_MOTION\n");
                osDelay(2); continue;
            }
            float gravity = scale*PitchGravityModel(q);
            // S形启动：反馈和重力前馈一起从零爬升，首尾斜率为零??
            float progress = (float)(HAL_GetTick() - torque_start_tick) / (float)torque_ramp_ms;
            if (progress > 1.0f)
                progress = 1.0f;
            float ramp_gain = progress * progress * (3.0f - 2.0f * progress);
            motor->mit.hold_ref = torque_hold_position + torque_hold_offset * ramp_gain;
            float correction = kp * (motor->mit.hold_ref - q) - kd * v;
            float torque = correction + gravity;
            gravity *= ramp_gain;
            torque *= ramp_gain;
            LIMIT_MIN_MAX(torque, -2.0f, 2.0f);
            // 比较时只使用爬升后的区间；力矩饱和时不把修正项当作有效保持数据??
            if (HAL_GetTick() - torque_start_tick >= torque_ramp_ms &&
                fabsf(torque) < 2.0f && isfinite(motor->measure.torque))
            {
                motor->mit.stats.hold_samples++;
                motor->mit.stats.feedback_correction_sum += correction;
                motor->mit.stats.measured_torque_sum += motor->measure.torque;
            }
            torque_samples++;
            torque_command_last=torque;
            torque_feedback_last=motor->measure.torque;
            torque_elapsed=HAL_GetTick()-torque_start_tick;
            pitch_gravity_ff=gravity;
            pitch_mit_command=torque;
            if (local_loop % 25 == 0)
                SEGGER_RTT_printf(0,"MITHOLD,ms:%u,q_mrad:%d,hold_mrad:%d,ff_mNm:%d,cmd_mNm:%d,actual_mNm:%d\n",
                    HAL_GetTick(),(int)(q*1000),(int)(motor->mit.hold_ref*1000),
                    (int)(gravity*1000),(int)(torque*1000),(int)(motor->measure.torque*1000));
            uint16_t p = float_to_uint(0, -motor->p_max, motor->p_max, 16);
            uint16_t v_encoded = float_to_uint(0, -motor->v_max, motor->v_max, 12);
            uint16_t t = float_to_uint(torque, -motor->t_max, motor->t_max, 12);
            uint8_t *b = motor->motor_can_instace->tx_buff;
            b[0]=p>>8; b[1]=p; b[2]=v_encoded>>4; b[3]=(v_encoded&15)<<4;
            b[4]=0; b[5]=0; b[6]=t>>8; b[7]=t;
        }
        else if (motor->native_mode == DM_NATIVE_MODE_POSVEL)
        {
            float p_cmd = set;
            float v_cmd = dm_posvel_vel_limit;
            memcpy(&motor->motor_can_instace->tx_buff[0], &p_cmd, 4);
            memcpy(&motor->motor_can_instace->tx_buff[4], &v_cmd, 4);
        }
        else if (motor->mit.pos_ctrl)
        {
            /* 纯MIT位置模式: 电机内部跑 PD + 重力前馈, MCU 只发目标
             *   p_des = set  (来自 posvel.pid_ref, 目标角度 rad)
             *   v_des = 0
             *   Kp/Kd = pitch_mit_kp / pitch_mit_kd (Ozone 可调)
             *   t_ff  = pitch_gravity_scale * PitchGravityModel(q)  (先 0)
             */
            float q = motor->measure.position;
            float kp = pitch_mit_kp, kd = pitch_mit_kd;
            float gravity = pitch_gravity_scale * PitchGravityModel(q);

            if (!isfinite(kp) || kp < 0.0f || kp > motor->kp_max) kp = 0.0f;
            if (!isfinite(kd) || kd < 0.0f || kd > motor->kd_max) kd = 0.0f;
            if (!isfinite(gravity)) gravity = 0.0f;
            LIMIT_MIN_MAX(gravity, -motor->t_max, motor->t_max);

            uint16_t p_enc  = float_to_uint(set,    -motor->p_max, motor->p_max, 16);
            uint16_t v_enc  = float_to_uint(0.0f,   -motor->v_max, motor->v_max, 12);
            uint16_t kp_enc = float_to_uint(kp,      0.0f,         motor->kp_max, 12);
            uint16_t kd_enc = float_to_uint(kd,      0.0f,         motor->kd_max, 12);
            uint16_t t_enc  = float_to_uint(gravity, -motor->t_max, motor->t_max, 12);

            uint8_t *b = motor->motor_can_instace->tx_buff;
            b[0] = (uint8_t)(p_enc >> 8);
            b[1] = (uint8_t)(p_enc);
            b[2] = (uint8_t)(v_enc >> 4);
            b[3] = (uint8_t)(((v_enc & 0xF) << 4) | (kp_enc >> 8));
            b[4] = (uint8_t)(kp_enc);
            b[5] = (uint8_t)(kd_enc >> 4);
            b[6] = (uint8_t)(((kd_enc & 0xF) << 4) | (t_enc >> 8));
            b[7] = (uint8_t)(t_enc);

            pitch_gravity_ff = gravity;
            pitch_mit_command = gravity;
        }
        else
        {
            // MIT速度模式(原逻辑, yaw和loader??
            motor_send_mailbox.position_des = float_to_uint(0, -motor->p_max, motor->p_max, 16);
            motor_send_mailbox.velocity_des = float_to_uint(pid_ref, -motor->v_max, motor->v_max, 12);
            motor_send_mailbox.Kp = float_to_uint(0, 0, motor->kp_max, 12);
            motor_send_mailbox.Kd = float_to_uint(2.0f, 0, motor->kd_max, 12);
            motor_send_mailbox.torque_des = float_to_uint(0, -motor->t_max, motor->t_max, 12);

            motor->motor_can_instace->tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
            motor->motor_can_instace->tx_buff[1] = (uint8_t)(motor_send_mailbox.position_des);
            motor->motor_can_instace->tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
            motor->motor_can_instace->tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
            motor->motor_can_instace->tx_buff[4] = (uint8_t)(motor_send_mailbox.Kp);
            motor->motor_can_instace->tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
            motor->motor_can_instace->tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
            motor->motor_can_instace->tx_buff[7] = (uint8_t)(motor_send_mailbox.torque_des);
        }

        // 组帧期间可能发生任务切换；下一轮优先发送失能帧。
        if (motor->posvel.stop_flag == MOTOR_STOP)
            continue;

        diag_pid_ref    = pid_ref;
        diag_native_mode = motor->native_mode;
#ifdef FDCAN
        diag_can_id     = motor->motor_can_instace->txconf.Identifier;
#else
        diag_can_id     = motor->motor_can_instace->txconf.StdId;
#endif
        memcpy((void*)diag_tx_buf32, motor->motor_can_instace->tx_buff, 8);

        tx_ret = CANTransmit(motor->motor_can_instace, 1);
        if (tx_ret) local_ok++; else local_fail++;
        if (tx_ret)
            dm_diag_tx_ok++;
        else
            dm_diag_tx_fail++;

        osDelay(2);
    }
}
void DMMotorControlInit()
{
    if (!idx)
        return;
    if (idx >= 1 && !dm_task_handle[0]) {
        osThreadDef(dm0, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[0] = osThreadCreate(osThread(dm0), dm_motor_instance[0]);
    }
    if (idx >= 2 && !dm_task_handle[1]) {
        osThreadDef(dm1, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[1] = osThreadCreate(osThread(dm1), dm_motor_instance[1]);
    }
    if (idx >= 3 && !dm_task_handle[2]) {
        osThreadDef(dm2, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[2] = osThreadCreate(osThread(dm2), dm_motor_instance[2]);
    }
    if (idx >= 4 && !dm_task_handle[3]) {
        osThreadDef(dm3, DMMotorTask, osPriorityNormal, 0, 256);
        dm_task_handle[3] = osThreadCreate(osThread(dm3), dm_motor_instance[3]);
    }
}
