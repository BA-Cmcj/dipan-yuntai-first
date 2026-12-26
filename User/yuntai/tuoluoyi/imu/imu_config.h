/**
 * imu_config.h — 陀螺仪层参数（两路 HiPNUC HI226）
 *
 * 两路 HI226 各接一路串口：USART2 / UART8，各自独立 DMA 循环接收 + 独立解码。
 * 数组下标 = 串口序号：0 = USART2，1 = UART8。
 *
 * 串口参数（8N1）在 CubeMX 里配置（Core/Src/usart.c、YAYA-duolun2.ioc）；
 * HI226 出厂默认 115200 8N1、100 Hz 旧格式。上电时 MCU 通过两路 UART TX 发 AT 指令
 * 自动把模块配成 460800 8N1、400 Hz、优先 0x91（IMUSOL，float 精度）；模块会掉电保存，
 * 之后上电即使已是高速配置也可重复发（115200 下发不生效则忽略，随后统一切 460800）。
 * 若模块不支持 AT+SETPTL=91（部分型号），固件仍兼容旧格式（0xB0/0xD0）400 Hz。
 */
#ifndef __IMU_CONFIG_H
#define __IMU_CONFIG_H

/* 陀螺仪路数 = 串口数 */
#define IMU_COUNT                       2U

/* 两路 HI226 的串口（接线时对照） */
#define IMU_INDEX_USART2                0U
#define IMU_INDEX_UART8                 1U

/* 每路 DMA 循环缓冲大小（字节，2 的幂）：115200 8N1 下约 11.5 KB/s，4 KB 约 0.35 s 数据 */
#define IMU_DMA_BUFFER_SIZE             4096U

/* 每 1 ms 从 DMA 缓冲搬走的字节上限（115200 下约 12 B/ms/路，留足余量） */
#define IMU_READ_CHUNK_SIZE             256U

/* 该路超过这么久没有解出新帧就当掉线（400 Hz 约 2.5 ms 一帧；留大余量） */
#define IMU_TIMEOUT_MS                  100U

/* ===== 高速/高精度配置（上电自动发 AT 指令）===== */
#define IMU_AUTO_CONFIG                 1U       /* 1 = 上电由 MCU 发 AT 配模块；0 = 直接用 IMU_FAST_BAUD 接收 */
#define IMU_BOOT_BAUD                   115200U  /* 发 AT 指令时的波特率（模块出厂默认） */
#define IMU_FAST_BAUD                   460800U  /* 正常接收波特率 */
#define IMU_FAST_ODR_HZ                 400U     /* 输出帧率（Hz）；400 Hz 需 460800 波特率 */
#define IMU_USE_0X91                    1U       /* 1 = 尝试 AT+SETPTL=91（float yaw/gyro）；不支持则自动回退旧格式 */
#define IMU_AT_BOOT_WAIT_MS             400U     /* 上电后等模块启动（ms） */
#define IMU_AT_CMD_GAP_MS               30U      /* AT 指令间隔（ms） */
#define IMU_AT_RESET_WAIT_MS            400U     /* AT+RST 后等模块重启（ms） */

/* 旧格式（HI226 出厂默认 0xD0 欧拉角帧）数据域最大长度：旧数据包组合最多 52 字节，
   超过它的帧（例如 0x91 的 76 字节）交给官方 SDK 解析，这里直接跳过 */
#define IMU_LEGACY_PAYLOAD_MAX          64U

/* 协议单位是弧度，监视变量统一换成度 */
#define IMU_RAD_TO_DEG                  57.29577951308232f

#endif /* __IMU_CONFIG_H */
