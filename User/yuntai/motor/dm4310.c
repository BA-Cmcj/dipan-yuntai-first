/**
 * dm4310.c — 达妙 DM4310 电机执行层（FDCAN2）
 *
 * 数据流：Gimbal_Task1ms 写速度指令/前馈力矩 -> Dm4310_Task1ms 每 1 ms 发一帧 MIT 帧
 * （kp=0、kd=GIMBAL_MIT_KD、v_des=速度指令、t_ff=前馈力矩）；FDCAN2 接收（Dm4310_OnRxFifo0）-> 解出角度/角速度/力矩。
 * 反馈超时（20 ms）发使能帧重试；断使能发失能帧。
 */
#include "dm4310.h"

#include "fdcan.h"
#include "gimbal_config.h"
#include "dm4310_protocol.h"
#include "main.h"

/* 达妙命令帧尾字节（前 7 字节全 0xFF） */
#define DM4310_CMD_ENABLE   0xFCU
#define DM4310_CMD_DISABLE  0xFDU

/* bus-off / 初始化卡死检查周期（ms） */
#define DM4310_CAN_CHECK_MS  100U

static volatile float    s_angle_deg;      /* 反馈角度（度） */
static volatile float    s_speed_dps;      /* 反馈角速度（度/秒） */
static volatile float    s_torque_nm;      /* 反馈力矩（Nm） */
static volatile uint32_t s_last_rx_tick;   /* 最近一帧反馈的 HAL tick */
static volatile uint8_t  s_feedback_state; /* 反馈 DATA[0] 高 4 位：0 失能 / 1 使能 */
static uint8_t s_online;                   /* 1 = 反馈正常（主循环内用） */
static uint8_t s_enable_request;           /* 控制层请求的使能状态 */
static float   s_speed_cmd_dps;            /* 控制层请求的速度指令（度/秒，正 = 电机正转） */
static float   s_torque_ff_nm;             /* 控制层请求的前馈力矩（Nm，正 = 电机正转） */
static uint16_t s_tick;
static uint8_t s_started;

volatile float g_dm4310_angle_deg;
volatile float g_dm4310_speed_dps;
volatile float g_dm4310_torque_nm;
volatile uint8_t g_dm4310_online;
volatile uint8_t g_dm4310_can_ready;   /* 1 = FDCAN 已退出初始化（有内核时钟） */

/** 发一帧 8 字节标准数据帧 */
static void send_frame(const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx = {0};

    tx.Identifier          = DM4310_CAN_ID;
    tx.IdType              = FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = FDCAN_DLC_BYTES_8;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker       = 0U;
    (void)HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx, data);
}

/** 发达妙使能/失能命令帧 */
static void send_command(uint8_t command)
{
    uint8_t data[8];
    uint8_t i;

    for (i = 0U; i < 7U; i++)
    {
        data[i] = 0xFFU;
    }
    data[7] = command;
    send_frame(data);
}

/** FDCAN2 接收处理：main.c 的 HAL_FDCAN_RxFifo0Callback 按实例分发进来；只认 8 字节标准帧且电机 ID 匹配，取空 FIFO */
void Dm4310_OnRxFifo0(uint32_t rxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx;
    uint8_t data[8];
    Dm4310_Feedback_t feedback;

    if ((rxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }
    while (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &rx, data) == HAL_OK)
    {
        if ((rx.IdType != FDCAN_STANDARD_ID) || (rx.DataLength != FDCAN_DLC_BYTES_8))
        {
            continue;
        }
        if (Dm4310_DecodeFeedback(data, &feedback) == 0)
        {
            continue;
        }
        s_angle_deg = feedback.angle_deg;
        s_speed_dps = feedback.speed_dps;
        s_torque_nm = feedback.torque_nm;
        s_feedback_state = feedback.state;
        s_last_rx_tick = HAL_GetTick();
    }
}

/** 1 = FDCAN 还停在初始化模式（INIT 没清掉：没内核时钟，或 bus-off 后硬件置位） */
static uint8_t can_in_init(void)
{
    return ((hfdcan2.Instance->CCCR & FDCAN_CCCR_INIT) != 0U) ? 1U : 0U;
}

/** 自恢复：bus-off 时硬件会置 INIT，Stop/Start 一次重新拉起来。
 *  CCU 旁路已在 MX_FDCAN1_Init 做一次（BCC=1/分频=1；bus-off 不清 CCU）；FDCAN1 启动后
 *  HAL 的 CCU 配置函数要求 FDCAN1 处于 READY，不能再调（错题 1/12），所以这里只 Stop/Start。 */
static void recover_can(void)
{
    if (can_in_init() == 0U)
    {
        return;
    }
    (void)HAL_FDCAN_Stop(&hfdcan2);
    (void)HAL_FDCAN_Start(&hfdcan2);
}

/** 初始化：滤波（全通过，中断里按电机 ID 识别）+ 接收中断 + 启动 FDCAN2 */
void Dm4310_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType       = FDCAN_STANDARD_ID;
    filter.FilterIndex  = 0U;
    filter.FilterType   = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1    = 0x000U;
    filter.FilterID2    = 0x000U;
    (void)HAL_FDCAN_ConfigFilter(&hfdcan2, &filter);
    (void)HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
    (void)HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U);

    s_angle_deg = 0.0f;
    s_speed_dps = 0.0f;
    s_torque_nm = 0.0f;
    s_last_rx_tick = 0U;
    s_feedback_state = 0U;
    s_online = 0U;
    s_enable_request = 0U;
    s_speed_cmd_dps = 0.0f;
    s_torque_ff_nm = 0.0f;
    s_tick = 0U;

    if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    {
        Error_Handler();
    }
    /* HAL_FDCAN_Start 只写 CCCR.INIT、不等硬件生效：读回确认真的退出初始化（CCU 旁路已在 MX_FDCAN1_Init 配好） */
    if (can_in_init() != 0U)
    {
        (void)HAL_FDCAN_Stop(&hfdcan2);
        (void)HAL_FDCAN_Start(&hfdcan2);
    }
    s_started = 1U;
    g_dm4310_can_ready = (can_in_init() == 0U) ? 1U : 0U;
}

/** 1 ms：每拍只发一帧——失能帧 / 使能帧（当心跳重试）/ MIT 速度帧（kp=0、kd、v_des） */
void Dm4310_Task1ms(void)
{
    uint8_t online;
    uint8_t frame[8];

    if (s_started == 0U)
    {
        return;
    }

    s_tick++;
    if ((s_tick % DM4310_CAN_CHECK_MS) == 0U)
    {
        recover_can();
        g_dm4310_can_ready = (can_in_init() == 0U) ? 1U : 0U;
    }

    online = (uint8_t)((s_last_rx_tick != 0U) &&
                       ((HAL_GetTick() - s_last_rx_tick) <= DM4310_FEEDBACK_TIMEOUT_MS));
    s_online = online;
    g_dm4310_online = online;
    g_dm4310_angle_deg = s_angle_deg;
    g_dm4310_speed_dps = s_speed_dps;
    g_dm4310_torque_nm = s_torque_nm;

    if (s_enable_request == 0U)
    {
        send_command(DM4310_CMD_DISABLE);
        return;
    }
    /* 没反馈或驱动器还没报使能：发使能帧当心跳，等反馈 state=1 */
    if ((online == 0U) || (s_feedback_state != 1U))
    {
        send_command(DM4310_CMD_ENABLE);
        return;
    }
    Dm4310_BuildMitFrame(frame, 0.0f, s_speed_cmd_dps / DM4310_RAD_TO_DEG, 0.0f,
                         GIMBAL_MIT_KD, s_torque_ff_nm);
    send_frame(frame);
}

/** 控制层请求使能/失能 */
void Dm4310_SetEnabled(uint8_t enabled)
{
    s_enable_request = (enabled != 0U) ? 1U : 0U;
}

/** 控制层设速度指令（度/秒，正 = 电机正转；换算成 rad/s 后写 MIT v_des） */
void Dm4310_SetSpeed(float speed_dps)
{
    s_speed_cmd_dps = speed_dps;
}

/** 控制层设 MIT 前馈力矩（Nm，正 = 电机正转） */
void Dm4310_SetTorqueFF(float torque_nm)
{
    s_torque_ff_nm = torque_nm;
}

uint8_t Dm4310_IsOnline(void)
{
    return s_online;
}
