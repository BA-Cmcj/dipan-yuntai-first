/**
 * dm4310.h — 达妙 DM4310 大 yaw 电机（FDCAN2，MIT 模式速度控制）
 *
 * 收：反馈帧按 DATA[0] 低 4 位电机 ID 识别（不依赖 MasterID）；解出角度/角速度/力矩。
 * 发：MIT 8 字节帧，kp = 0、kd = GIMBAL_MIT_KD、v_des = 速度指令、t_ff = 前馈力矩；使能/失能帧单独发。
 */
#ifndef __DM4310_H
#define __DM4310_H

#include <stdint.h>

/* Live Watch 用（1 ms 更新）：反馈角度/角速度、在线标志、CAN 是否已启动 */
extern volatile float g_dm4310_angle_deg;
extern volatile float g_dm4310_speed_dps;
extern volatile float g_dm4310_torque_nm;     /* 反馈力矩（Nm），辨识摩擦/负载用 */
extern volatile uint8_t g_dm4310_online;
extern volatile uint8_t g_dm4310_can_ready;  /* 0 = FDCAN 卡在初始化（没有内核时钟/bus-off） */

/** 初始化：FDCAN2 滤波/接收中断 + 启动 CAN（在 MX_FDCAN2_Init 之后调用） */
void Dm4310_Init(void);

/** 1 ms：反馈超时判掉线；按请求发使能/失能/速度帧 */
void Dm4310_Task1ms(void);

/** FDCAN2 接收：main.c 的 HAL_FDCAN_RxFifo0Callback 按实例分发进来；rxFifo0ITs = HAL 回调传入的标志 */
void Dm4310_OnRxFifo0(uint32_t rxFifo0ITs);

/** 请求使能；反馈正常时由 Task1ms 发使能帧，掉线/请求 0 时发失能帧 */
void Dm4310_SetEnabled(uint8_t enabled);

/** 设速度指令（度/秒，正 = 电机正转），按协议量程换算成 v_des */
void Dm4310_SetSpeed(float speed_dps);

/** 设 MIT 前馈力矩（Nm，正 = 电机正转）；与速度指令一起在下一帧发送 */
void Dm4310_SetTorqueFF(float torque_nm);

uint8_t Dm4310_IsOnline(void);

#endif /* __DM4310_H */
