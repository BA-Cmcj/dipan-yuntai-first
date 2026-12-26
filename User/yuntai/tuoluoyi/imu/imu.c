/**
 * imu.c — 两路 HI226 的解析与监视变量
 *
 * 同一条字节流同时喂两个解析器：
 *   1. imu_hi226_legacy：HI226 出厂默认旧格式（0xD0 欧拉角）；
 *   2. 官方 hipnuc_decoder：0x91(IMUSOL)/0x81/0x83。
 * 帧标签不同、各解各的，不会重复出数据；Device 用哪种输出都能拿到 yaw。
 */
#include "imu.h"

#include "main.h"
#include "hipnuc_decoder.h"
#include "imu_hi226_legacy.h"
#include "imu_uart.h"

volatile float g_imu_yaw_deg[IMU_COUNT];
volatile float g_imu_yaw_rate_dps[IMU_COUNT];
volatile float g_imu_pitch_deg[IMU_COUNT];
volatile float g_imu_roll_deg[IMU_COUNT];
volatile uint32_t g_imu_byte_count[IMU_COUNT];
volatile uint32_t g_imu_frame_count[IMU_COUNT];
volatile uint32_t g_imu_0x91_frame_count[IMU_COUNT];
volatile uint32_t g_imu_legacy_frame_count[IMU_COUNT];
volatile uint16_t g_imu_frame_rate_hz[IMU_COUNT];
volatile uint32_t g_imu_error_count[IMU_COUNT];
volatile uint8_t g_imu_online[IMU_COUNT];

static hipnuc_decoder_t s_decoder[IMU_COUNT];       /* 官方 SDK 解码器（0x91 等） */
static ImuLegacyState_t s_legacy[IMU_COUNT];        /* 旧格式兜底解析器（0xD0） */
static uint32_t s_last_frame_tick[IMU_COUNT];       /* 最近一帧的 HAL tick，判掉线 */
static uint32_t s_fps_tick;                         /* 帧率统计窗口起点 */
static uint32_t s_fps_frames[IMU_COUNT];            /* 窗口起点时的帧计数 */
static uint8_t s_read_buffer[IMU_READ_CHUNK_SIZE];  /* 搬运用缓冲（CPU 访问，DTCM 即可） */

/** 上电初始化：两路解码器清零，启动 DMA 接收 */
void Imu_Init(void)
{
    uint8_t index;

    for (index = 0U; index < IMU_COUNT; index++)
    {
        hipnuc_decoder_init(&s_decoder[index]);
        ImuLegacy_Init(&s_legacy[index]);
        s_last_frame_tick[index] = 0U;
        g_imu_yaw_deg[index] = 0.0f;
        g_imu_yaw_rate_dps[index] = 0.0f;
        g_imu_pitch_deg[index] = 0.0f;
        g_imu_roll_deg[index] = 0.0f;
        g_imu_byte_count[index] = 0U;
        g_imu_frame_count[index] = 0U;
        g_imu_0x91_frame_count[index] = 0U;
        g_imu_legacy_frame_count[index] = 0U;
        g_imu_frame_rate_hz[index] = 0U;
        g_imu_error_count[index] = 0U;
        g_imu_online[index] = 0U;
        s_fps_frames[index] = 0U;
    }

    /* 上电自动给两路 HI226 发 AT 配置（460800/400Hz/0x91），再启动 DMA 接收 */
    ImuUart_BootConfig();
    s_fps_tick = HAL_GetTick();
    ImuUart_Start();
}

/** 1 ms 任务：两路取字节，先走旧格式兜底、再走官方解码，最后更新监视变量 */
void Imu_Task1ms(void)
{
    const uint32_t now = HAL_GetTick();
    uint8_t index;

    for (index = 0U; index < IMU_COUNT; index++)
    {
        size_t length = ImuUart_Read(index, s_read_buffer, IMU_READ_CHUNK_SIZE);
        size_t i;

        g_imu_byte_count[index] += (uint32_t)length;

        /* 旧格式（HI226 出厂默认）兜底：逐字节过帧状态机，解出 0xB0 角速度 / 0xD0 欧拉角 */
        for (i = 0U; i < length; i++)
        {
            if (ImuLegacy_Feed(&s_legacy[index], s_read_buffer[i]) == 1)
            {
                g_imu_yaw_deg[index] = s_legacy[index].yaw_deg;
                g_imu_yaw_rate_dps[index] = s_legacy[index].yaw_rate_dps;
                g_imu_pitch_deg[index] = s_legacy[index].pitch_deg;
                g_imu_roll_deg[index] = s_legacy[index].roll_deg;
                g_imu_frame_count[index]++;
                g_imu_legacy_frame_count[index]++;
                s_last_frame_tick[index] = now;
            }
        }

        /* 官方格式（0x91 等）：同一段字节喂 SDK 的流式解码器 */
        {
            const uint8_t *cursor = s_read_buffer;
            size_t remaining = length;
            hipnuc_data_t data;
            int event;

            while ((event = hipnuc_decoder_feed(&s_decoder[index], &cursor, &remaining, &data)) != 0)
            {
                if (event != HIPNUC_EV_DATA)
                {
                    continue; /* 文本行（命令回复等）不处理 */
                }
                if ((data.valid & HIPNUC_VALID_YAW) != 0U)
                {
                    g_imu_yaw_deg[index] = data.yaw * IMU_RAD_TO_DEG;
                }
                if ((data.valid & HIPNUC_VALID_GYR) != 0U)
                {
                    g_imu_yaw_rate_dps[index] = data.gyr[2] * IMU_RAD_TO_DEG;
                }
                if ((data.valid & HIPNUC_VALID_ROLL_PITCH) != 0U)
                {
                    g_imu_roll_deg[index] = data.roll * IMU_RAD_TO_DEG;
                    g_imu_pitch_deg[index] = data.pitch * IMU_RAD_TO_DEG;
                }
                g_imu_frame_count[index]++;
                g_imu_0x91_frame_count[index]++;
                s_last_frame_tick[index] = now;
            }
        }

        g_imu_online[index] =
            (uint8_t)(((g_imu_frame_count[index] != 0U) && ((now - s_last_frame_tick[index]) <= IMU_TIMEOUT_MS))
                          ? 1U
                          : 0U);
        g_imu_error_count[index] =
            s_decoder[index].crc_errors + s_legacy[index].crc_error_count + ImuUart_GetErrorCount(index);
    }

    /* 1 s 窗口帧率：确认模块确实在 IMU_FAST_ODR_HZ（400 Hz）输出 */
    if ((now - s_fps_tick) >= 1000U)
    {
        uint32_t dt = now - s_fps_tick;
        for (index = 0U; index < IMU_COUNT; index++)
        {
            g_imu_frame_rate_hz[index] =
                (uint16_t)(((g_imu_frame_count[index] - s_fps_frames[index]) * 1000U) / dt);
            s_fps_frames[index] = g_imu_frame_count[index];
        }
        s_fps_tick = now;
    }
}
