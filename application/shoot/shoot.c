#include "shoot.h"
#include "shoot_motor.h"

#include "robot_def.h"
#include "robot_cmd.h"
#include "message_center.h"
#include "bsp_dwt.h"

/* ==================== 状态与输入 ==================== */

typedef enum
{
    SHOOT_DISABLED,     // 整车失能或没有有效指令
    SHOOT_WHEELS_ONLY,  // 调试开关禁止拨弹，只更新允许使用的摩擦轮
    SHOOT_NORMAL,       // 按指令更新摩擦轮和拨盘
    SHOOT_REVERSING,    // 卡弹反转期间保留摩擦轮和单发状态
} ShootState_e;

typedef enum
{
    LOADER_IDLE,    // 停止或等待摩擦轮起转
    LOADER_SINGLE,  // 单发计时中
    LOADER_BURST,   // 连发
} LoaderState_e;

static struct
{
    Subscriber_t    *sub;
    Shoot_Ctrl_Cmd_s cmd;
    uint8_t          left_enable;
    uint8_t          right_enable;
#ifdef DBUS
    SentryMode_e     mode;
#endif
} shoot_input;

// Ozone 观察入口。单发请求最多缓存一发，与正在执行的单发分开记录。
static struct
{
    ShootState_e  state;
    LoaderState_e loader;
    uint8_t       single_pending;
    uint8_t       friction_on;
    float         friction_start_ms;
    float         single_start_ms;
    float         reverse_start_ms;
} g_shoot_run;

static void ResetLoader(void)
{
    g_shoot_run.loader         = LOADER_IDLE;
    g_shoot_run.single_pending = 0;
}

static void StopShoot(void)
{
    ShootMotorStop();
    ResetLoader();
    g_shoot_run.state       = SHOOT_DISABLED;
    g_shoot_run.friction_on = 0;
#ifdef DBUS
    shoot_input.mode = SENTRY_DISABLED;
#endif
}

void ShootInit(void)
{
    ShootMotorInit();
#ifdef DBUS
    StopShoot();
#endif
    shoot_input.sub = SubRegister("shoot_cmd", sizeof(Shoot_Ctrl_Cmd_s));
}

static uint8_t ReadShootCommand(void)
{
    shoot_input.left_enable  = g_shoot.left_enable;
    shoot_input.right_enable = g_shoot.right_enable;

#ifdef DBUS
    SentryMode_e mode = RobotCMDMode();
    uint8_t received  = SubGetMessage(shoot_input.sub, &shoot_input.cmd);

    // 对时等待、失能或指令中断都要立即停机，优先于单发和卡弹保护。
    if (!received || mode == SENTRY_DISABLED || shoot_input.cmd.shoot_mode != SHOOT_ON)
        return 0;

    // 切档先清掉旧请求，本周期仍可执行新档位的指令。
    if (mode != shoot_input.mode)
    {
        StopShoot();
        shoot_input.mode = mode;
    }
#else
    // 天地飞沿用原有指令来源，不参与 DBUS 档位判断。
    SubGetMessage(shoot_input.sub, &shoot_input.cmd);
#endif
    return 1;
}

/* ==================== 摩擦轮与拨盘 ==================== */

static void SetWheel(DJIMotorInstance *wheel, uint8_t enabled, uint8_t on)
{
    if (!enabled)
        DJIMotorStop(wheel);
    else if (on)
        DJIMotorEnable(wheel);

    // 正常关轮只给零速，保留闭环刹车；调试开关关闭才失能。
    DJIMotorSetRef(wheel, enabled && on ? g_shoot.friction_speed : 0.0f);
}

static void UpdateFriction(float now)
{
    uint8_t on   = shoot_input.cmd.friction_mode == FRICTION_ON;
    uint8_t both = on && shoot_input.left_enable && shoot_input.right_enable;

    if (both && !g_shoot_run.friction_on)
        g_shoot_run.friction_start_ms = now;
    g_shoot_run.friction_on = both;

    SetWheel(g_shoot.left, shoot_input.left_enable, on);
    SetWheel(g_shoot.right, shoot_input.right_enable, on);
}

// 单发请求只占一拍。后续 LOAD_STOP 不取消已经登记或正在计时的单发。
static LoaderState_e SingleShotState(float now, uint8_t ready)
{
    if (g_shoot_run.loader != LOADER_SINGLE)
    {
        if (!g_shoot_run.single_pending || !ready)
            return LOADER_IDLE;

        g_shoot_run.single_pending  = 0;
        g_shoot_run.single_start_ms = now;
    }

    // 当前单发到期先停一拍，已缓存的下一发留给下个周期处理。
    float elapsed = now - g_shoot_run.single_start_ms;
    return elapsed < g_shoot.single_shot_ms ? LOADER_SINGLE : LOADER_IDLE;
}

static void UpdateLoader(float now)
{
    uint8_t ready = now - g_shoot_run.friction_start_ms >= g_shoot.friction_spinup_ms;

    if (!g_shoot_run.friction_on)
    {
        ResetLoader();
    }
    else if (shoot_input.cmd.load_mode == LOAD_BURSTFIRE)
    {
        g_shoot_run.loader         = ready ? LOADER_BURST : LOADER_IDLE;
        g_shoot_run.single_pending = 0;
    }
    else
    {
        g_shoot_run.loader = SingleShotState(now, ready);
    }

    float speed = g_shoot_run.loader == LOADER_IDLE ? 0.0f : g_shoot.loader_fire_speed;
    DMMotorSetRef(g_shoot.loader, speed);
}

/* ==================== 发射状态机 ==================== */

static ShootState_e SelectShootState(uint8_t allowed, float now)
{
    if (!allowed)
        return SHOOT_DISABLED;

    if (!shoot_input.left_enable || !shoot_input.right_enable || !g_shoot.loader_enable)
        return SHOOT_WHEELS_ONLY;

    // 反转或起转等待期间也要登记新的单发请求。
    if (shoot_input.cmd.load_mode == LOAD_1_BULLET)
        g_shoot_run.single_pending = 1;

    if (g_shoot_run.state == SHOOT_REVERSING)
        return SHOOT_REVERSING;

    if (g_shoot.loader->measure.torque > g_shoot.jam_torque)
    {
        g_shoot_run.reverse_start_ms = now;
        return SHOOT_REVERSING;
    }
    return SHOOT_NORMAL;
}

static void RunShootState(float now)
{
    switch (g_shoot_run.state)
    {
    case SHOOT_WHEELS_ONLY:
        DMMotorStop(g_shoot.loader);
        DMMotorSetRef(g_shoot.loader, 0.0f);
        ResetLoader();
        UpdateFriction(now);
        break;

    case SHOOT_NORMAL:
        DMMotorEnable(g_shoot.loader);
        UpdateFriction(now);
        UpdateLoader(now);
        break;

    case SHOOT_REVERSING:
        // 沿用原时序：超时这一拍仍反转，下一拍重新检查扭矩。
        DMMotorEnable(g_shoot.loader);
        DMMotorSetRef(g_shoot.loader, g_shoot.reverse_speed);
        if (now - g_shoot_run.reverse_start_ms > g_shoot.reverse_ms)
            g_shoot_run.state = SHOOT_NORMAL;
        break;

    case SHOOT_DISABLED:
    default:
        StopShoot();
        break;
    }
}

void ShootTask(void)
{
    uint8_t allowed = ReadShootCommand();
    float now       = DWT_GetTimeline_ms();

    g_shoot_run.state = SelectShootState(allowed, now);
    RunShootState(now);
}
