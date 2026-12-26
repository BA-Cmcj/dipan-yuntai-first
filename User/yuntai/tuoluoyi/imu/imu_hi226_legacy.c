/**
 * imu_hi226_legacy.c — HI226 旧格式帧（0x5A 0xA5 帧头 + 0xD0 欧拉角 / 0xB0 角速度）兜底解析
 *
 * 数据流：串口字节 -> 本文件的帧状态机 -> 0xD0 欧拉角、0xB0 角速度（Z 轴 = yaw 角速度）。
 * 帧格式见 HI226 手册 p9：5A A5 | 数据域长度(2B 小端) | CRC(2B 小端) | 数据域；
 * CRC16/XMODEM（poly 0x1021、初值 0），覆盖帧头+长度+数据域（不含 CRC 本身）。
 * 数据域由若干数据包组成，每个包 1 字节标签 + 数据（p10/p11）。
 */
#include "imu_hi226_legacy.h"

/* 帧接收阶段 */
#define STAGE_SYNC1      0U   /* 等帧头第一个字节 0x5A */
#define STAGE_SYNC2      1U   /* 等帧头第二个字节 0xA5 */
#define STAGE_LENGTH_LOW 2U   /* 数据域长度低字节 */
#define STAGE_LENGTH_HIGH 3U  /* 数据域长度高字节 */
#define STAGE_CRC_LOW    4U   /* CRC 低字节 */
#define STAGE_CRC_HIGH   5U   /* CRC 高字节 */
#define STAGE_PAYLOAD    6U   /* 数据域 */
#define STAGE_SKIP       7U   /* 非旧格式帧：整帧丢掉 */

/* 旧格式数据包标签（手册 p10/p11） */
#define LEGACY_TAG_USER_ID    0x90U
#define LEGACY_TAG_ACC        0xA0U
#define LEGACY_TAG_GYR        0xB0U
#define LEGACY_TAG_MAG        0xC0U
#define LEGACY_TAG_EULER      0xD0U
#define LEGACY_TAG_QUAT       0xD1U
#define LEGACY_TAG_PRESSURE   0xF0U

/** 旧格式数据包标签 -> 整个数据包长度（含标签字节，手册 p10/p11） */
static uint16_t item_total_length(uint8_t tag)
{
    switch (tag)
    {
    case LEGACY_TAG_USER_ID: return 2U;
    case LEGACY_TAG_ACC:     return 7U;
    case LEGACY_TAG_GYR:     return 7U;
    case LEGACY_TAG_MAG:     return 7U;
    case LEGACY_TAG_EULER:   return 7U;
    case LEGACY_TAG_QUAT:    return 17U;
    case LEGACY_TAG_PRESSURE: return 5U;
    default:                 return 0U; /* 未知标签：不是旧格式组合（例如 0x91） */
    }
}

/** CRC16/XMODEM 单字节更新：poly 0x1021、初值 0、MSB first（手册 p9 同算法） */
static uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
    uint8_t bit;

    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (bit = 0U; bit < 8U; bit++)
    {
        if ((crc & 0x8000U) != 0U)
        {
            crc = (uint16_t)((crc << 1) ^ 0x1021U);
        }
        else
        {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/** 数据域里的小端 int16 */
static int16_t read_int16_le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

/** 清回等帧头状态（crc 错误计数保留） */
static void reset_frame(ImuLegacyState_t *state)
{
    state->stage = STAGE_SYNC1;
    state->payload_length = 0U;
    state->payload_index = 0U;
    state->crc_calculated = 0U;
    state->crc_received = 0U;
}

/** 清回等帧头状态（含 CRC 错误计数，上电初始化用） */
void ImuLegacy_Init(ImuLegacyState_t *state)
{
    reset_frame(state);
    state->skip_length = 0U;
    state->crc_error_count = 0U;
    state->yaw_deg = 0.0f;
    state->pitch_deg = 0.0f;
    state->roll_deg = 0.0f;
    state->yaw_rate_dps = 0.0f;
}

/** 遍历数据域：校验整组旧格式数据包，取 0xD0 欧拉角和 0xB0 角速度（单位见手册 p11） */
static int decode_payload(ImuLegacyState_t *state)
{
    uint16_t index = 0U;
    int euler_found = 0;

    while (index < state->payload_length)
    {
        const uint8_t *item = &state->frame[4U + index];
        uint16_t item_length = item_total_length(item[0]);

        if ((item_length == 0U) || ((uint16_t)(index + item_length) > state->payload_length))
        {
            return 0; /* 不是旧格式组合帧（例如 0x91），交给官方 SDK */
        }
        if (item[0] == LEGACY_TAG_EULER)
        {
            /* 顺序 Pitch/Roll/Yaw，Pitch/Roll 0.01°、Yaw 0.1°（手册 p11） */
            state->pitch_deg = (float)read_int16_le(&item[1]) * 0.01f;
            state->roll_deg = (float)read_int16_le(&item[3]) * 0.01f;
            state->yaw_deg = (float)read_int16_le(&item[5]) * 0.1f;
            euler_found = 1;
        }
        else if (item[0] == LEGACY_TAG_GYR)
        {
            /* 角速度 X/Y/Z，单位 0.1°/s；偏航角速度取 Z 轴（逆时针为正） */
            state->yaw_rate_dps = (float)read_int16_le(&item[5]) * 0.1f;
        }
        index = (uint16_t)(index + item_length);
    }

    return euler_found;
}

/** 喂一个字节，凑齐一帧后校验 CRC 并解析 */
int ImuLegacy_Feed(ImuLegacyState_t *state, uint8_t byte)
{
    switch (state->stage)
    {
    case STAGE_SYNC1:
        if (byte == 0x5AU)
        {
            state->frame[0] = byte;
            state->crc_calculated = crc16_update(0U, byte);
            state->stage = STAGE_SYNC2;
        }
        return 0;

    case STAGE_SYNC2:
        if (byte == 0xA5U)
        {
            state->frame[1] = byte;
            state->crc_calculated = crc16_update(state->crc_calculated, byte);
            state->stage = STAGE_LENGTH_LOW;
        }
        else if (byte == 0x5AU) /* 连续两个 0x5A：把当前字节当作新帧头 */
        {
            state->frame[0] = byte;
            state->crc_calculated = crc16_update(0U, byte);
        }
        else
        {
            state->stage = STAGE_SYNC1;
        }
        return 0;

    case STAGE_LENGTH_LOW:
        state->frame[2] = byte;
        state->crc_calculated = crc16_update(state->crc_calculated, byte);
        state->stage = STAGE_LENGTH_HIGH;
        return 0;

    case STAGE_LENGTH_HIGH:
        state->frame[3] = byte;
        state->crc_calculated = crc16_update(state->crc_calculated, byte);
        state->payload_length = (uint16_t)((uint16_t)state->frame[2] | ((uint16_t)state->frame[3] << 8));
        if ((state->payload_length == 0U) || (state->payload_length > 512U))
        {
            /* 长度非法：这次“帧头”是假的（数据里的 5A A5），退回去重新找帧头；
               当前字节本身可能就是新的帧头 */
            reset_frame(state);
            if (byte == 0x5AU)
            {
                state->frame[0] = byte;
                state->crc_calculated = crc16_update(0U, byte);
                state->stage = STAGE_SYNC2;
            }
        }
        else if (state->payload_length > IMU_LEGACY_PAYLOAD_MAX)
        {
            /* 非旧格式帧（如 0x91 的 76 字节数据域）：跳过 CRC + 数据域 */
            state->skip_length = (uint16_t)(state->payload_length + 2U);
            state->stage = STAGE_SKIP;
        }
        else
        {
            state->payload_index = 0U;
            state->stage = STAGE_CRC_LOW;
        }
        return 0;

    case STAGE_CRC_LOW:
        state->crc_received = byte;
        state->stage = STAGE_CRC_HIGH;
        return 0;

    case STAGE_CRC_HIGH:
        state->crc_received = (uint16_t)(state->crc_received | ((uint16_t)byte << 8));
        state->stage = STAGE_PAYLOAD;
        return 0;

    case STAGE_PAYLOAD:
        state->frame[4U + state->payload_index] = byte;
        state->crc_calculated = crc16_update(state->crc_calculated, byte);
        state->payload_index++;
        if (state->payload_index < state->payload_length)
        {
            return 0;
        }
        if (state->crc_calculated != state->crc_received)
        {
            state->crc_error_count++;
            reset_frame(state);
            return -1;
        }
        {
            int decoded = decode_payload(state);

            reset_frame(state);
            return decoded;
        }

    case STAGE_SKIP: /* 非旧格式帧：丢完剩余字节再回等帧头 */
        if (state->skip_length > 0U)
        {
            state->skip_length--;
        }
        if (state->skip_length == 0U)
        {
            reset_frame(state);
        }
        return 0;

    default:
        reset_frame(state);
        return 0;
    }
}
