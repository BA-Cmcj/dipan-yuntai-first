/*
 * vehicle.c — 车体控制层：遥控 -> x/y/w -> 逆解 -> 8 个电机目标
 *
 * 控制路线从这里看：remote_to_command() 把 g_rc 变成 x/y/w（-1..+1），
 * VehicleMath_Inverse() 逆解出每轮方向角/矢量（算法在 vehicle_math.c），
 * 再按最短路径 + 斜坡写成 g_6020_* / g_3508_*（换向时 3508 直接给目标，不过斜坡）。
 * 模式滑块（VEH_FOLLOW_SLIDER，0/1/2）：0 = 跟随关闭（旋转 w = 遥控左摇杆老方法；云台在 gimbal 里锁定保持）；
 *   1 = 跟随（w = follow_w() 按 4310 编码角相对初始值的偏差给；2° 死区/90° 满档/中间线性；云台照常吃左摇杆）；
 *   2 = 准备（只有云台受遥控；底盘 enable 清 0 -> stop_all，arm 拨上也不动）。
 *   平移 x/y 始终来自遥控（档 2 底盘禁用时自然不动），不受影响。
 */
#include "vehicle.h"
#include "dm4310.h"
#include "gimbal.h"
#include "gimbal_config.h"
#include "motor_can.h"
#include "remote_control.h"
#include "vehicle_config.h"
#include "vehicle_math.h"

/* 模式滑块与档位定义在 gimbal_config.h / vehicle_config.h 两处（云台/底盘各自入口），必须一致 */
_Static_assert(VEH_FOLLOW_SLIDER == GIMBAL_MODE_SLIDER,
               "VEH_FOLLOW_SLIDER must equal GIMBAL_MODE_SLIDER (same follow/prep mode slider)");
_Static_assert((VEH_FOLLOW_LEVEL == GIMBAL_MODE_FOLLOW) && (VEH_PREP_LEVEL == GIMBAL_MODE_PREP),
               "VEH_FOLLOW_LEVEL/VEH_PREP_LEVEL must match GIMBAL_MODE_FOLLOW/GIMBAL_MODE_PREP");

typedef struct
{
    uint8_t enable;
    uint8_t follow;
    float   x;
    float   y;
    float   w;
} Vehicle_Cmd_t;

static Vehicle_Cmd_t s_command;                 /* 本拍车体命令 */

volatile float g_chassis_follow_angle_deg;      /* 跟随用的 4310 编码角（°） */
volatile float g_chassis_follow_error_deg;      /* 相对初始值的误差（°） */

static float s_rpm_ramp[VEH_MODULE_COUNT];      /* 斜坡后的 3508 目标（rpm） */
static float s_hold_deg[VEH_MODULE_COUNT];      /* 零矢量时保持的 6020 目标角（度） */

static const float s_steer_sign[VEH_MODULE_COUNT]   = VEH_6020_SIGN;
static const float s_drive_sign[VEH_MODULE_COUNT]   = VEH_3508_SIGN;
static const float s_home_deg[VEH_MODULE_COUNT]     = VEH_6020_HOME_DEG;
static const float s_theta_deg[VEH_MODULE_COUNT]    = VEH_6020_THETA_ZERO_DEG;

static uint8_t s_homing;        /* 1 = 使能后正在归位 */
static uint8_t s_enabled_last;  /* 上一拍使能状态（抓 0->1 上升沿） */

/** 停车：电机目标清零、放开使能（不走斜坡，断使能要立刻停） */
static void stop_all(void)
{
    uint8_t i;

    s_homing       = 0U;
    s_enabled_last = 0U;

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        s_rpm_ramp[i]        = 0.0f;
        s_hold_deg[i]        = 0.0f;
        g_6020_run[i]        = 0U;
        g_3508_run[i]        = 0U;
    }
}



/** 上电初始化：车体命令/斜坡/电机目标清零 */
void Vehicle_Init(void)
{
    s_command.enable = 0U;
    s_command.follow = 0U;
    s_command.x      = 0.0f;
    s_command.y      = 0.0f;
    s_command.w      = 0.0f;

    g_chassis_follow_angle_deg = 0.0f;
    g_chassis_follow_error_deg = 0.0f;

    stop_all();
}

//看着不爽两个全放前面来hehe




/** 摇杆原始值（±1000）-> -1..+1；死区内当 0 */
static float axis_to_unit(int16_t axis_value)
{
    if ((axis_value >= -siqu) && (axis_value <= siqu)) { return 0.0f; }

    return (float)axis_value / 1000.0f;
}





/** 底盘跟随：4310 编码角相对初始值的误差（°）-> 旋转指令 w（-1..+1）；
 *  死区（2°）内 w=0 停；>= FULL_DEG(90°) 满档（同遥控满杆）；死区..FULL 线性 (|e|-DZ)/(FULL-DZ)；方向随 GIMBAL_ENCODER_SIGN。
 *  12-20 01:xx 用户要求把死区加回来并设 2°（去掉过 0.1° 停稳 + 纯自转收尾线性；现恢复原逆解/300 rpm 下限） */
static float follow_w(float error_deg)
{
    float abs_error = (error_deg < 0.0f) ? -error_deg : error_deg;
    float magnitude;

    if (abs_error <= VEH_FOLLOW_DEADZONE_DEG) { return 0.0f; }
    if (abs_error >= VEH_FOLLOW_FULL_DEG) { magnitude = 1.0f; }
    else { magnitude = (abs_error - VEH_FOLLOW_DEADZONE_DEG) / (VEH_FOLLOW_FULL_DEG - VEH_FOLLOW_DEADZONE_DEG); }

    return ((error_deg < 0.0f) ? -magnitude : magnitude) * GIMBAL_ENCODER_SIGN;
}

/** 遥控 -> 车体命令：取值/死区/符号/三档模式（模式滑块 0=老方法/1=跟随/>=2=准备-底盘不启用；w 的切换在任务里做） */
static void remote_to_command(const volatile RC_State_t *rc, Vehicle_Cmd_t *command)
{
    uint16_t mode         = rc->sliders[VEH_FOLLOW_SLIDER];
    uint8_t drive_switch  = (rc->sliders[VEH_ARM_SLIDER] >= (uint16_t)VEH_ARM_LEVEL) ? 1U : 0U;
    uint8_t follow_switch = ((mode >= (uint16_t)VEH_FOLLOW_LEVEL) && (mode < (uint16_t)VEH_PREP_LEVEL)) ? 1U : 0U;
    uint8_t prep_switch   = (mode >= (uint16_t)VEH_PREP_LEVEL) ? 1U : 0U;

    /* 档 2（准备）：底盘不启用（即使 arm 滑块拨上）；只有云台受遥控（gimbal 侧按模式滑块 ≥1 吃遥控） */
    command->enable = ((rc->enabled != 0U) && (drive_switch != 0U) && (prep_switch == 0U)) ? 1U : 0U;
    command->follow = follow_switch;
    command->x      = axis_to_unit(rc->axes[VEH_AXIS_VX]) * VEH_VX_SIGN;
    command->y      = axis_to_unit(rc->axes[VEH_AXIS_VY]) * VEH_VY_SIGN;
    command->w      = axis_to_unit(rc->axes[VEH_AXIS_W])  * VEH_W_SIGN;
}






/** 1ms：遥控/跟随 -> x/y/w -> 每模组转向角/轮速 */
void Vehicle_Task1ms(void)
{
    VehicleMath_Wheel_t wheel[VEH_MODULE_COUNT];
    float   accel_step = VEH_RPM_ACCEL * VEH_CTRL_DT_S;
    float   decel_step = VEH_RPM_DECEL * VEH_CTRL_DT_S;
    float   follow_error_deg = VehicleMath_AngleDiff(g_dm4310_angle_deg, GIMBAL_ENCODER_HOME_DEG);
    uint8_t i;

    /* 监视：4310 编码角 + 相对初始值误差（底盘跟随用；不管跟不跟随都刷新） */
    g_chassis_follow_angle_deg = g_dm4310_angle_deg;
    g_chassis_follow_error_deg = follow_error_deg;

    remote_to_command(&g_rc, &s_command);

    if (s_command.enable == 0U)
    {
        stop_all();
        return;
    }

    /* 模式滑块：1 = 跟随 -> 旋转 w 由 4310 编码角误差给（2° 死区/90° 满档/中间线性；归位完成前先 0，不退回老方法）；
     * 0 = 跟随关闭 -> 保留遥控左摇杆的 w（老方法；云台在 gimbal 里锁定保持、不吃左摇杆）；
     * >=2 = 准备 -> remote_to_command 已把 enable 清 0，上面 stop_all 已返回（底盘不启用）。平移 x/y 不受影响。 */
    if (s_command.follow != 0U)
    {
        s_command.w = (g_gimbal_homed != 0U) ? follow_w(follow_error_deg) : 0.0f;
    }

    /* 遥控每次使能（0->1）先归位到“各轮” 0° 位置一次；归位期间 3508 不动 */
    if (s_enabled_last == 0U) { s_homing = 1U; }
    s_enabled_last = 1U;

    if (s_homing != 0U)
    {
        uint8_t aligned = 1U;

        for (i = 0U; i < VEH_MODULE_COUNT; i++)
        {
            float   current_deg = MotorCan_GetSteerAngleDeg(i);
            /* 归位到上电角度（取离当前最近的整圈等价角），不是 ±180 的轮线 */
            float   target_deg  = current_deg + VehicleMath_AngleDiff(s_home_deg[i], current_deg);
            float   angle_error = VehicleMath_AngleDiff(target_deg, current_deg);

            if (angle_error < 0.0f) { angle_error = -angle_error; }
            if (angle_error > VEH_HOMING_DONE_DEG) { aligned = 0U; }

            s_rpm_ramp[i]        = 0.0f;
            s_hold_deg[i]        = target_deg;
            g_6020_run[i]        = 1U;
            g_6020_target_deg[i] = target_deg;
            g_3508_run[i]        = 1U;
            g_3508_target_rpm[i] = 0;
        }

        if (aligned != 0U) { s_homing = 0U; }
        return;
    }

    VehicleMath_Inverse(s_command.x, s_command.y, s_command.w, wheel);
    //逆解函数在这，藏在math区了

    for (i = 0U; i < VEH_MODULE_COUNT; i++)
    {
        float   current_deg = MotorCan_GetSteerAngleDeg(i);
        float   target_deg;
        float   target_rpm;
        uint8_t reversed = 0U;

        if (wheel[i].vector < 0.0001f)
        {
            target_deg = s_hold_deg[i];     /* 没动：锁住上次目标角，别让轮子被外力带跑 */
        }
        else
        {
            /* 6020 目标 = theta 坐标 + 车体方向角 * 安装方向；走最短路径 */
            target_deg = s_theta_deg[i] + wheel[i].theta * s_steer_sign[i];
            target_deg = VehicleMath_SteerTarget(target_deg, current_deg, &reversed);
            s_hold_deg[i] = target_deg;
        }

        /* 3508 目标转速：矢量大小映射的 rpm；最短路径走了半圈就反向 */
        target_rpm = (float)wheel[i].rpm * s_drive_sign[i];
        if (reversed != 0U) { target_rpm = -target_rpm; }

        /* 3508 不等 6020：换向也不停驱动（实测等 6020 转到位反而让车体不连贯）。
         * 换向不过斜坡：换向要跨过 0（目标转速和当前斜坡值反号），走斜坡响应很慢，
         * 直接给目标；同向加减速仍按斜坡逼近，避免阶跃。 */
        if ((target_rpm * s_rpm_ramp[i]) < 0.0f)
        {
            s_rpm_ramp[i] = target_rpm;
        }
        else
        {
            s_rpm_ramp[i] = VehicleMath_Ramp(s_rpm_ramp[i], target_rpm, accel_step, decel_step);
        }

        g_6020_run[i]        = 1U;
        g_6020_target_deg[i] = target_deg;
        g_3508_run[i]        = 1U;
        g_3508_target_rpm[i] = (int16_t)s_rpm_ramp[i];
    }
}
