/**
 * imu_hi226_legacy.h — HI226 出厂默认旧格式（0x90/A0/B0/C0/D0/F0）兜底解析：欧拉角 + 角速度
 *
 * 新版 HiPNUC SDK 只解 0x91(IMUSOL)/0x81/0x83；HI226 出厂默认输出的是旧格式组合帧
 * （手册 p12：90,A0,B0,C0,D0,F0，每帧 41 字节），所以这里单独补 0xD0 欧拉角和
 * 0xB0 角速度解析，模块不改配置也能直接出 yaw / yaw 角速度。官方格式仍由
 * hipnuc_decoder 解析，两条路互不干扰。
 */
#ifndef __IMU_HI226_LEGACY_H
#define __IMU_HI226_LEGACY_H

#include <stdint.h>

#include "imu_config.h"

/* 一路旧格式解析器的状态（两路 IMU 各一个） */
typedef struct
{
    uint8_t stage;                 /* 帧接收阶段：0 = 等帧头 */
    uint16_t payload_length;       /* 本帧数据域长度 */
    uint16_t payload_index;        /* 已收数据域字节数 */
    uint16_t skip_length;          /* 非旧格式帧剩余要丢掉的字节数 */
    uint16_t crc_calculated;       /* 边收边算的 CRC16/XMODEM */
    uint16_t crc_received;         /* 帧里带的 CRC（小端） */
    uint32_t crc_error_count;      /* 本路 CRC/格式错误计数 */
    float yaw_deg;                 /* 最近一帧的航向角（度，逆时针为正） */
    float pitch_deg;               /* 最近一帧的俯仰角（度） */
    float roll_deg;                /* 最近一帧的横滚角（度） */
    float yaw_rate_dps;            /* 最近一帧的偏航角速度（度/秒，陀螺 Z 轴，逆时针为正） */
    uint8_t frame[4U + IMU_LEGACY_PAYLOAD_MAX]; /* 当前帧：4 字节帧头 + 数据域 */
} ImuLegacyState_t;

/** 清零一路旧格式解析状态（上电调用） */
void ImuLegacy_Init(ImuLegacyState_t *state);

/**
 * 喂一个字节。凑齐一帧、CRC 通过且含 0xD0 欧拉角时返回 1，角度写在 state 的
 * yaw_deg/pitch_deg/roll_deg（度）；返回 0 = 还没凑齐一帧或该帧不含欧拉角
 * （例如 0x91 帧）；返回 -1 = 这一帧 CRC 错。
 */
int ImuLegacy_Feed(ImuLegacyState_t *state, uint8_t byte);

#endif /* __IMU_HI226_LEGACY_H */
