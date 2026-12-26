/**
 * vehicle.h — 车体控制层
 *
 * 每 1ms 由 main.c 调用：
 *   g_rc ──► x/y/w ──►（使能归位 / 逆解 / 最短路径 / 斜坡）──► g_6020_* / g_3508_*
 *
 * 已实现：遥控->x/y/w（取值/死区/符号/行驶开关）、每轮 0° 位置、遥控使能先归位、
 *         四轮逆解（vehicle_math.c）、最短路径、斜坡（换向时 3508 直接给目标、不等 6020）、
 *         模式滑块三档（0=跟随关闭/老方法旋转；1=跟随：旋转 w 由 4310 编码角相对初始值给；2=准备：底盘不启用）。
 * 底部模块：m3508.c（速度环）/ gm6020.c（角度环）/ motor_can.c（CAN 收发调度）/
 *           remote_control.c（链路 g_rc）/ pid.c / gimbal.c（g_gimbal_homed）/ dm4310.c（4310 编码角）。
 * 参数入口：vehicle_config.h。
 */
#ifndef __VEHICLE_H
#define __VEHICLE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Live Watch（1 ms 更新）：底盘跟随用的 4310 编码角（°，单圈 ±180；与 g_dm4310_angle_deg 同值）与
 * 相对初始值误差（° = wrap(编码角 − GIMBAL_ENCODER_HOME_DEG)；正 = 编码角相对初始值增大，与 GIMBAL_ENCODER_SIGN 同向） */
extern volatile float g_chassis_follow_angle_deg;
extern volatile float g_chassis_follow_error_deg;

/** 上电初始化：车体命令/斜坡/归位状态/电机目标清零（停车）。在 main 里、MotorCan_Init 之后调用 */
void Vehicle_Init(void);

/** 每 1ms 调一次（在 MotorCan_Task1ms 之前）：遥控/跟随 -> x/y/w -> 归位/逆解 -> 写目标 */
void Vehicle_Task1ms(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_H */
