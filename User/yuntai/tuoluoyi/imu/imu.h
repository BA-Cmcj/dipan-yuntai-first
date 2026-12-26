/**
 * imu.h — 陀螺仪层：两路 HI226 的上电初始化、1 ms 解码、监视变量
 *
 * 数据流：imu_uart（DMA 字节流）-> 旧格式兜底解析 / 官方 hipnuc_decoder -> g_imu_*
 * 每路一个解码器，互不干扰；只取 roll/pitch/yaw + yaw 角速度，单位统一为度 / 度每秒。
 */
#ifndef __IMU_H
#define __IMU_H

#include <stdint.h>

#include "imu_config.h"

/* 监视变量（Live Watch）：下标 = 0 USART2 / 1 UART8 */
extern volatile float g_imu_yaw_deg[IMU_COUNT];        /* 偏航角，度；相对航向，上电为零位附近，±180°，逆时针为正 */
extern volatile float g_imu_yaw_rate_dps[IMU_COUNT];   /* 偏航角速度，度/秒；陀螺 Z 轴，逆时针为正 */
extern volatile float g_imu_pitch_deg[IMU_COUNT];      /* 俯仰角，度 */
extern volatile float g_imu_roll_deg[IMU_COUNT];       /* 横滚角，度 */
extern volatile uint32_t g_imu_byte_count[IMU_COUNT];  /* 串口收到的总字节数（查接线/波特率用） */
extern volatile uint32_t g_imu_frame_count[IMU_COUNT]; /* 解出的数据帧计数（看有没有在收） */
extern volatile uint32_t g_imu_0x91_frame_count[IMU_COUNT];   /* 官方 0x91 帧数（高精度 float 格式确认用） */
extern volatile uint32_t g_imu_legacy_frame_count[IMU_COUNT]; /* 旧格式 0xB0/0xD0 帧数（回退格式确认用） */
extern volatile uint16_t g_imu_frame_rate_hz[IMU_COUNT];       /* 最近 1 s 实测帧率（应 ≈ IMU_FAST_ODR_HZ） */
extern volatile uint32_t g_imu_error_count[IMU_COUNT]; /* 串口错误 + 帧 CRC 错误计数 */
extern volatile uint8_t g_imu_online[IMU_COUNT];       /* 1 = 最近 IMU_TIMEOUT_MS 内收到帧 */

/** 上电初始化：清状态、启动两路 DMA 接收（在 MX_USARTx_UART_Init 之后调用） */
void Imu_Init(void);

/** 1 ms 任务：两路取字节 -> 解码 -> 更新监视变量 */
void Imu_Task1ms(void);

#endif /* __IMU_H */
