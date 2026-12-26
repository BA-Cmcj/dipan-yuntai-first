/**
 * imu_uart.h — 两路陀螺仪串口的 DMA 循环接收（STM32 HAL）
 *
 * 每路 UART 用 DMA 循环模式写一块 4 KB 缓冲，ImuUart_Read() 按 DMA 当前写位置
 * 取走新字节（和 HiPNUC 官方 imu_uart.c 的 DMA 模式同一做法）。
 * DMA 缓冲必须放 RAM_D1（链接脚本 .dma_buffer 段）：DTCM 不能被 DMA1 访问。
 */
#ifndef __IMU_UART_H
#define __IMU_UART_H

#include <stddef.h>
#include <stdint.h>

#include "imu_config.h"

/** 上电配置：必要时通过 UART TX 给两路 HI226 发 AT 指令（波特率/帧率/0x91），并切到高速波特率 */
void ImuUart_BootConfig(void);

/** 启动两路 UART 的 DMA 循环接收（上电初始化调用一次） */
void ImuUart_Start(void);

/** 取走 index 路自上次调用以来收到的字节，最多 size 个；返回实际个数 */
size_t ImuUart_Read(uint8_t index, uint8_t *buffer, size_t size);

/** index 路的 UART 错误计数（ORE 等） */
uint32_t ImuUart_GetErrorCount(uint8_t index);

#endif /* __IMU_UART_H */
