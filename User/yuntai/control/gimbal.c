/**
 * gimbal.c — 云台控制层（大 yaw，陀螺仪位置闭环）
 *
 * 摇杆积分虚拟目标 θt -> 位置环 PI（死区/保护）-> 世界系力矩（P/I/摩擦前馈）
 * + MIT 速度环世界阻尼（kd）+ 底盘角速度补偿 -> DM4310 MIT 速度/力矩前馈帧。
 * 上电/每次使能先做 4310 编码器归位；模式滑块 0 = 锁定当前绝对角，1/2 = 吃遥控。
 */
#include "gimbal.h"

#include <math.h>

#include "gimbal_config.h"
#include "dm4310.h"
#include "imu.h"
#include "remote_control.h"

#if (GIMBAL_IMU_INDEX >= IMU_COUNT)
#error "GIMBAL_IMU_INDEX must be a valid IMU index (0 = USART2, 1 = UART8)"
#endif
_Static_assert(GIMBAL_HOMING_STEP_MAX_DEG < GIMBAL_LOCK_ANGLE_DEG,
               "GIMBAL_HOMING_STEP_MAX_DEG must be < GIMBAL_LOCK_ANGLE_DEG (90 deg protection)");

static float    s_target_deg;       /* 虚拟目标绝对角（±180，逆时针为正） */
static float    s_integral_nm;      /* 位置环积分力矩（Nm，世界系） */
static uint16_t s_blocked_ms;       /* 积分到上限且基本不动的连续时间（ms） */
static uint8_t  s_enabled_last;     /* 上一拍使能 */
static uint8_t  s_homing;           /* 1 = 正在做 4310 编码器归位 */
static uint8_t  s_homed;            /* 1 = 本次使能已归位完成 */
static uint8_t  s_home_pending;     /* 1 = 等使能/在线后开始归位 */
static uint16_t s_homing_ms;        /* 归位持续时间（ms） */
static float    s_homing_best_err;  /* 归位过程中的最小 |编码差|（°） */
static uint16_t s_homing_stall_ms;  /* 编码差无进展的连续时间（ms） */
static uint8_t  s_hold_last;        /* 上一拍是否处于锁定档 */

volatile float g_gimbal_target_deg;
volatile float g_gimbal_speed_cmd_dps;
volatile float g_gimbal_torque_ff_nm;    /* 发给 DM4310 的 t_ff（Nm，已乘 MOTOR_SIGN） */
volatile float g_gimbal_integral_nm;     /* 位置环积分力矩（Nm，世界系；诊断用） */
volatile float g_gimbal_friction_ff_nm;  /* 关节摩擦前馈（Nm，世界系；诊断用） */
volatile uint8_t g_gimbal_locked;
volatile uint8_t g_gimbal_homed;

/** 角度折到 (-180, 180]，逆时针为正 */
static float wrap_deg(float deg)
{
    while (deg > 180.0f)
    {
        deg -= 360.0f;
    }
    while (deg <= -180.0f)
    {
        deg += 360.0f;
    }
    return deg;
}

/** 摇杆 ±1000 -> -1..+1，死区内当 0 */
static float axis_to_unit(int16_t axis_value)
{
    if ((axis_value >= -GIMBAL_DEADZONE) && (axis_value <= GIMBAL_DEADZONE))
    {
        return 0.0f;
    }
    return (float)axis_value / 1000.0f;
}

/** 保护/失能：目标改成当前实际角，清积分和堵转计时 */
static void reset_target_to_actual(float gyro_deg)
{
    s_target_deg = wrap_deg(gyro_deg);
    s_integral_nm = 0.0f;
    s_blocked_ms = 0U;
}

/** 归位中止：不自动重试，下次使能/恢复再归位 */
static void homing_abort(float gyro_deg)
{
    s_homing = 0U;
    s_homed = 0U;
    s_home_pending = 0U;
    reset_target_to_actual(gyro_deg);
}

/** 编码器归位一拍：到 HOME 容差内且停稳完成；无进展/超时中止；否则目标相对当前陀螺限幅追 HOME */
static void homing_step(float gyro_deg, float gyro_dps)
{
    float encoder_error = wrap_deg(GIMBAL_ENCODER_HOME_DEG - g_dm4310_angle_deg);
    float abs_error = (encoder_error < 0.0f) ? -encoder_error : encoder_error;

    s_homing_ms++;
    if ((abs_error <= GIMBAL_HOMING_DONE_DEG) &&
        (gyro_dps <= GIMBAL_LOCK_SPEED_DPS) && (gyro_dps >= -GIMBAL_LOCK_SPEED_DPS))
    {
        s_homing = 0U;
        s_homed = 1U;
        s_target_deg = wrap_deg(gyro_deg);
        s_integral_nm = 0.0f;
        s_blocked_ms = 0U;
        return;
    }

    /* 无进展早退：死区内不计停滞，交给超时 */
    if (abs_error < (s_homing_best_err - GIMBAL_HOMING_PROGRESS_DEG))
    {
        s_homing_best_err = abs_error;
        s_homing_stall_ms = 0U;
    }
    else if (abs_error > GIMBAL_HOMING_STALL_IGNORE_DEG)
    {
        s_homing_stall_ms++;
    }
    else
    {
        s_homing_stall_ms = 0U;
    }

    if (s_homing_stall_ms >= GIMBAL_HOMING_STALL_MS)
    {
        homing_abort(gyro_deg);
        return;
    }

    if (s_homing_ms >= GIMBAL_HOMING_TIMEOUT_MS)
    {
        homing_abort(gyro_deg);
        return;
    }

    if (encoder_error > GIMBAL_HOMING_STEP_MAX_DEG)
    {
        encoder_error = GIMBAL_HOMING_STEP_MAX_DEG;
    }
    else if (encoder_error < -GIMBAL_HOMING_STEP_MAX_DEG)
    {
        encoder_error = -GIMBAL_HOMING_STEP_MAX_DEG;
    }
    s_target_deg = wrap_deg(gyro_deg + (GIMBAL_ENCODER_SIGN * encoder_error));
}

/** 上电初始化：目标取当前陀螺 yaw，标记归位待做 */
void Gimbal_Init(void)
{
    Dm4310_Init();

    s_target_deg = wrap_deg(g_imu_yaw_deg[GIMBAL_IMU_INDEX]);
    s_integral_nm = 0.0f;
    s_blocked_ms = 0U;
    s_enabled_last = 0U;
    s_homing = 0U;
    s_homed = 0U;
    s_home_pending = 1U;
    s_homing_ms = 0U;
    s_homing_best_err = 999.0f;
    s_homing_stall_ms = 0U;
    s_hold_last = 0U;
    g_gimbal_target_deg = s_target_deg;
    g_gimbal_speed_cmd_dps = 0.0f;
    g_gimbal_torque_ff_nm = 0.0f;
    g_gimbal_integral_nm = 0.0f;
    g_gimbal_friction_ff_nm = 0.0f;
    g_gimbal_locked = 0U;
    g_gimbal_homed = 0U;
    Dm4310_SetSpeed(0.0f);
    Dm4310_SetTorqueFF(0.0f);
    Dm4310_SetEnabled(0U);
}

/** 1 ms：编码器归位 / 摇杆积分 -> 位置环 PI + 摩擦前馈 -> MIT 速度阻尼/底盘补偿 -> 4310 */
void Gimbal_Task1ms(void)
{
    uint8_t enable = (uint8_t)(g_rc.enabled != 0U);
    uint8_t online = ((Dm4310_IsOnline() != 0U) && (g_imu_online[GIMBAL_IMU_INDEX] != 0U)) ? 1U : 0U;
    float gyro_deg = g_imu_yaw_deg[GIMBAL_IMU_INDEX];
    float gyro_dps = g_imu_yaw_rate_dps[GIMBAL_IMU_INDEX];
    float stick = 0.0f;
    float rate_feedforward = 0.0f;
    float angle_error;
    float torque_pos;
    float friction_ff = 0.0f;
    float torque_ff_world;
    float torque_ff_motor;
    float chassis_rate_dps;
    float rel_speed_des_dps;
    float speed_command;
    float deadzone_deg;
    float position_kp;
    float position_ki;
    float homing_boost;
    uint8_t homing_active;
    uint8_t in_deadzone;
    uint8_t hold;

    Dm4310_SetEnabled(enable);
    hold = (g_rc.sliders[GIMBAL_MODE_SLIDER] == (uint16_t)GIMBAL_MODE_HOLD) ? 1U : 0U;

    /* 未使能 / 离线：指令 0、目标跟当前角、清完成标志 */
    if ((enable == 0U) || (online == 0U))
    {
        s_enabled_last = enable;
        s_homing = 0U;
        s_homed = 0U;
        s_home_pending = 1U;
        s_homing_ms = 0U;
        s_homing_best_err = 999.0f;
        s_homing_stall_ms = 0U;
        s_hold_last = 0U;
        reset_target_to_actual(gyro_deg);
        g_gimbal_target_deg = s_target_deg;
        g_gimbal_speed_cmd_dps = 0.0f;
        g_gimbal_torque_ff_nm = 0.0f;
        g_gimbal_integral_nm = 0.0f;
        g_gimbal_friction_ff_nm = 0.0f;
        g_gimbal_locked = 0U;
        g_gimbal_homed = 0U;
        Dm4310_SetSpeed(0.0f);
        Dm4310_SetTorqueFF(0.0f);
        return;
    }

    /* 使能首拍不输出，就地判一次是否已在 HOME */
    if (s_enabled_last == 0U)
    {
        s_enabled_last = 1U;
        reset_target_to_actual(gyro_deg);
        if (s_home_pending != 0U)
        {
            s_home_pending = 0U;
            s_homing = 1U;
            s_homing_ms = 0U;
            s_homing_best_err = 999.0f;
            s_homing_stall_ms = 0U;
            homing_step(gyro_deg, gyro_dps);
        }
        g_gimbal_target_deg = s_target_deg;
        g_gimbal_speed_cmd_dps = 0.0f;
        g_gimbal_torque_ff_nm = 0.0f;
        g_gimbal_integral_nm = 0.0f;
        g_gimbal_friction_ff_nm = 0.0f;
        g_gimbal_locked = 0U;
        g_gimbal_homed = s_homed;
        Dm4310_SetSpeed(0.0f);
        Dm4310_SetTorqueFF(0.0f);
        return;
    }
    s_enabled_last = 1U;

    if (s_home_pending != 0U)
    {
        s_home_pending = 0U;
        s_homing = 1U;
        s_homing_ms = 0U;
        s_homing_best_err = 999.0f;
        s_homing_stall_ms = 0U;
    }

    if (s_homing != 0U)
    {
        homing_step(gyro_deg, gyro_dps);
    }
    else if (hold != 0U)
    {
        /* 锁定档：进入当拍目标锚到当前陀螺 yaw，之后保持，不吃摇杆 */
        if (s_hold_last == 0U)
        {
            s_target_deg = wrap_deg(gyro_deg);
            s_integral_nm = 0.0f;
            s_blocked_ms = 0U;
        }
        stick = 0.0f;
        rate_feedforward = 0.0f;
        s_hold_last = 1U;
    }
    else
    {
        /* 跟随/准备档：摇杆积分目标，同时作前馈角速度 */
        stick = axis_to_unit(g_rc.axes[GIMBAL_AXIS_YAW]) * GIMBAL_YAW_SIGN;
        rate_feedforward = stick * GIMBAL_YAW_RATE_DPS;
        s_target_deg = wrap_deg(s_target_deg + rate_feedforward * GIMBAL_CTRL_DT_S);
        s_hold_last = 0U;
    }

    homing_active = s_homing;
    deadzone_deg = (homing_active != 0U) ? GIMBAL_HOMING_DONE_DEG : GIMBAL_VIRTUAL_DEADZONE_DEG;
    position_kp  = (homing_active != 0U) ? GIMBAL_HOMING_KP_NM_PER_RAD : GIMBAL_POSITION_KP_NM_PER_RAD;
    position_ki  = (homing_active != 0U) ? GIMBAL_HOMING_KI_NM_PER_RAD_S : GIMBAL_POSITION_KI_NM_PER_RAD_S;

    /* 单圈最短误差；≥90° 保护把目标改回实际 */
    angle_error = wrap_deg(s_target_deg - gyro_deg);
    in_deadzone = 0U;
    if ((angle_error >= GIMBAL_LOCK_ANGLE_DEG) || (angle_error <= -GIMBAL_LOCK_ANGLE_DEG))
    {
        reset_target_to_actual(gyro_deg);
        angle_error = 0.0f;
        in_deadzone = 1U;
    }
    else
    {
        if ((angle_error * s_integral_nm) < 0.0f)
        {
            s_integral_nm = 0.0f;
            s_blocked_ms = 0U;
        }

        if ((angle_error > deadzone_deg) || (angle_error < -deadzone_deg))
        {
            s_integral_nm += position_ki * (angle_error * GIMBAL_DEG_TO_RAD) * GIMBAL_CTRL_DT_S;
            if (s_integral_nm > GIMBAL_INTEGRAL_MAX_NM)
            {
                s_integral_nm = GIMBAL_INTEGRAL_MAX_NM;
            }
            else if (s_integral_nm < -GIMBAL_INTEGRAL_MAX_NM)
            {
                s_integral_nm = -GIMBAL_INTEGRAL_MAX_NM;
            }

            if (((s_integral_nm >= GIMBAL_INTEGRAL_MAX_NM) || (s_integral_nm <= -GIMBAL_INTEGRAL_MAX_NM)) &&
                (gyro_dps <= GIMBAL_LOCK_SPEED_DPS) && (gyro_dps >= -GIMBAL_LOCK_SPEED_DPS))
            {
                s_blocked_ms++;
                if (s_blocked_ms >= GIMBAL_BLOCKED_CONFIRM_MS)
                {
                    reset_target_to_actual(gyro_deg);
                    angle_error = 0.0f;
                    in_deadzone = 1U;
                    if (s_homing != 0U)
                    {
                        s_homing = 0U;
                        s_homed = 0U;
                        s_home_pending = 0U;
                    }
                }
            }
            else
            {
                s_blocked_ms = 0U;
            }
        }
        else
        {
            /* 死区内：P=0、积分冻结保留（相持提供保持力矩；归位清），目标保持 */
            if (homing_active != 0U)
            {
                s_integral_nm = 0.0f;
            }
            angle_error = 0.0f;
            in_deadzone = 1U;
            s_blocked_ms = 0U;
        }
    }

    /* 归位近目标助推（力矩域，DONE < |误差| ≤ BOOST_RANGE） */
    homing_boost = 0.0f;
    if ((homing_active != 0U) && ((angle_error > deadzone_deg) || (angle_error < -deadzone_deg)) &&
        (angle_error <= GIMBAL_HOMING_BOOST_RANGE_DEG) && (angle_error >= -GIMBAL_HOMING_BOOST_RANGE_DEG))
    {
        homing_boost = (angle_error > 0.0f) ? GIMBAL_HOMING_BOOST_NM : -GIMBAL_HOMING_BOOST_NM;
    }

    /* 世界系力矩：位置环 P/I + 归位助推 + 关节摩擦前馈（停杆/打杆共用；底盘转动时按期望关节速度抵消摩擦） */
    chassis_rate_dps = gyro_dps - (GIMBAL_ENCODER_SIGN * g_dm4310_speed_dps);
    rel_speed_des_dps = rate_feedforward - chassis_rate_dps;
    if ((homing_active == 0U) && (fabsf(rel_speed_des_dps) > GIMBAL_FRICTION_FF_MIN_DPS))
    {
        float span = GIMBAL_FRICTION_FF_SOFT_DPS - GIMBAL_FRICTION_FF_MIN_DPS;
        float ramp = (span > 0.0f)
                         ? ((fabsf(rel_speed_des_dps) - GIMBAL_FRICTION_FF_MIN_DPS) / span)
                         : 1.0f;
        if (ramp > 1.0f)
        {
            ramp = 1.0f;
        }
        friction_ff = ((rel_speed_des_dps > 0.0f) ? GIMBAL_FRICTION_FF_NM : -GIMBAL_FRICTION_FF_NM) * ramp
                      + GIMBAL_FRICTION_FF_VISC_NM_PER_RAD_S * (rel_speed_des_dps * GIMBAL_DEG_TO_RAD);
    }

    torque_pos = (position_kp * (angle_error * GIMBAL_DEG_TO_RAD)) + s_integral_nm + homing_boost;
    torque_ff_world = torque_pos + friction_ff;
    if (torque_ff_world > DM4310_T_MAX)
    {
        torque_ff_world = DM4310_T_MAX;
    }
    else if (torque_ff_world < DM4310_T_MIN)
    {
        torque_ff_world = DM4310_T_MIN;
    }
    torque_ff_motor = torque_ff_world * GIMBAL_MOTOR_SIGN;

    /* MIT 速度指令只做世界系前馈（摇杆速率）与底盘角速度补偿；阻尼由 GIMBAL_MIT_KD 提供 */
    speed_command = rate_feedforward - chassis_rate_dps;
    if (speed_command > GIMBAL_SPEED_CMD_MAX_DPS)
    {
        speed_command = GIMBAL_SPEED_CMD_MAX_DPS;
    }
    else if (speed_command < -GIMBAL_SPEED_CMD_MAX_DPS)
    {
        speed_command = -GIMBAL_SPEED_CMD_MAX_DPS;
    }
    speed_command *= GIMBAL_MOTOR_SIGN;

    g_gimbal_target_deg = s_target_deg;
    g_gimbal_speed_cmd_dps = speed_command;
    g_gimbal_torque_ff_nm = torque_ff_motor;
    g_gimbal_integral_nm = s_integral_nm;
    g_gimbal_friction_ff_nm = friction_ff;
    g_gimbal_locked = ((stick == 0.0f) && (in_deadzone != 0U) &&
                       (gyro_dps <= GIMBAL_LOCK_SPEED_DPS) && (gyro_dps >= -GIMBAL_LOCK_SPEED_DPS)) ? 1U : 0U;
    g_gimbal_homed = s_homed;
    Dm4310_SetSpeed(speed_command);
    Dm4310_SetTorqueFF(torque_ff_motor);
}
