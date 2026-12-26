/**
 * gimbal.h — 云台控制层（大 yaw）
 *
 * 数据流：g_rc 左摇杆 -> 虚拟目标绝对角（积分）-> 位置环 PI（世界系力矩）+ 摩擦前馈
 * -> MIT 世界阻尼/底盘补偿 -> 4310 v_des + t_ff。
 * 模式滑块（GIMBAL_MODE_SLIDER，0/1/2）：0=跟随关闭 -> 云台保持当前绝对角、不吃遥控（目标锚到当前陀螺 yaw）；
 *   1=跟随、2=准备 -> 云台吃遥控（2 时底盘在 vehicle 里禁用）。
 */
#ifndef __GIMBAL_H
#define __GIMBAL_H

#include <stdint.h>

/* Live Watch（1 ms 更新）：虚拟目标绝对角、发给 4310 的速度/力矩前馈、诊断量、是否在目标死区内停稳 */
extern volatile float g_gimbal_target_deg;
extern volatile float g_gimbal_speed_cmd_dps;
extern volatile float g_gimbal_torque_ff_nm;    /* 发给 DM4310 的 t_ff（Nm，已乘 MOTOR_SIGN） */
extern volatile float g_gimbal_integral_nm;     /* 位置环积分力矩（Nm，世界系） */
extern volatile float g_gimbal_friction_ff_nm;  /* 关节摩擦前馈（Nm，世界系） */
extern volatile uint8_t g_gimbal_locked;

/* 上电/使能编码器归位完成标志：1 = 本次使能 4310 已到 GIMBAL_ENCODER_HOME_DEG 并锁定（底盘跟随据此放行）；
 * 0 = 归位中 / 未使能 / 4310 或陀螺掉线 / 归位被保护或超时中止（下次使能/恢复会重新归位） */
extern volatile uint8_t g_gimbal_homed;

/** 上电初始化：电机层 + 虚拟目标初值（= 当前陀螺仪绝对角） */
void Gimbal_Init(void);

/** 1 ms：摇杆积分 -> 虚拟目标 -> 位置环 PI + 摩擦前馈 -> MIT 世界阻尼/底盘补偿 -> 4310 速度/力矩前馈 */
void Gimbal_Task1ms(void);

#endif /* __GIMBAL_H */
