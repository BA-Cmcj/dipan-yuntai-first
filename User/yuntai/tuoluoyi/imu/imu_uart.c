/**
 * imu_uart.c — 两路陀螺仪串口的 DMA 循环接收
 *
 * 数据流：UART(n) --DMA循环--> s_dma_buffer[n] --ImuUart_Read--> imu.c 解码
 * 两路互不干扰；DMA 缓冲放链接脚本的 .dma_buffer 段（RAM_D1，DMA1 可访问）。
 * 对应 CubeMX 配置：USART2_RX = DMA1_Stream0、UART8_RX = DMA1_Stream1，均为
 * Circular / Byte / MemInc，UART 错误中断在启动后关掉（ORE 由 Read 轮询清）。
 * 上电配置：通过 UART TX 给 HI226 发 AT 指令（115200 下发、模块复位后切 460800 接收）。
 */
#include "imu_uart.h"

#include "main.h"
#include "usart.h"

#if (IMU_AUTO_CONFIG != 0U)
_Static_assert(IMU_FAST_BAUD == 460800U, "update IMU AT command strings if IMU_FAST_BAUD changes");
_Static_assert(IMU_FAST_ODR_HZ == 400U, "update IMU AT command strings if IMU_FAST_ODR_HZ changes");
#endif

/* 发 AT 用的波特率（模块出厂默认）；两路 UART 上电先按此波特率发指令 */
#define IMU_AT_BOOT_BAUD  115200U

/* 两路 DMA 循环缓冲：32 字节对齐，放 RAM_D1；DTCM 里的 .bss 不能被 DMA1 访问 */
static uint8_t s_dma_buffer[IMU_COUNT][IMU_DMA_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/** 一路 UART 的接收状态 */
typedef struct
{
    UART_HandleTypeDef *handle;    /* HAL 句柄（huart2 / huart8） */
    uint8_t *buffer;               /* 这一路的 DMA 循环缓冲 */
    uint32_t tail;                 /* 主循环下一个要读的位置 */
    volatile uint32_t error_count; /* ORE / 重启次数，监视用 */
} ImuUartPort_t;

static ImuUartPort_t s_port[IMU_COUNT] = {
    { &huart2, s_dma_buffer[IMU_INDEX_USART2], 0U, 0U },
    { &huart8, s_dma_buffer[IMU_INDEX_UART8], 0U, 0U },
};

/** 启动/重启一路 UART 的 DMA 循环接收；UART 错误中断关掉（ORE 在 Read 里轮询清） */
static void start_receive(ImuUartPort_t *port)
{
    UART_HandleTypeDef *handle = port->handle;

    port->tail = 0U;
    if (handle->hdmarx->State != HAL_DMA_STATE_READY)
    {
        HAL_DMA_Init(handle->hdmarx); /* 停掉可能残留的 DMA 传输 */
    }
    __HAL_UART_CLEAR_OREFLAG(handle);
    HAL_UART_Receive_DMA(handle, port->buffer, IMU_DMA_BUFFER_SIZE);
    __HAL_UART_DISABLE_IT(handle, UART_IT_ERR);
}

/** 改一路 UART 波特率（重新初始化 UART/DMA；只在启动 DMA 前调用） */
static void set_baud(UART_HandleTypeDef *handle, uint32_t baud)
{
    if (handle->Init.BaudRate == baud)
    {
        return;
    }
    (void)HAL_UART_DeInit(handle);
    handle->Init.BaudRate = baud;
    if (HAL_UART_Init(handle) != HAL_OK)
    {
        Error_Handler();
    }
    (void)HAL_UARTEx_DisableFifoMode(handle);
}

/** 阻塞发送一条 AT 指令（含 CRLF） */
static void send_at(UART_HandleTypeDef *handle, const char *cmd, uint16_t length)
{
    (void)HAL_UART_Transmit(handle, (uint8_t *)cmd, length, 100U);
}

/** 上电给模块发 AT 配置，并切到高速接收波特率 */
void ImuUart_BootConfig(void)
{
#if (IMU_AUTO_CONFIG != 0U)
    static const char cmd_setptl[] = "AT+SETPTL=91\r\n";
    static const char cmd_baud[]   = "AT+BAUD=460800\r\n";
    static const char cmd_odr[]    = "AT+ODR=400\r\n";
    static const char cmd_rst[]    = "AT+RST\r\n";
    uint8_t index;
    uint8_t pass;

    for (index = 0U; index < IMU_COUNT; index++)
    {
        set_baud(s_port[index].handle, IMU_AT_BOOT_BAUD);
    }

    /* 等模块上电启动；模块若已是高速配置，115200 下发不生效会被忽略，随后统一切 460800 */
    HAL_Delay(IMU_AT_BOOT_WAIT_MS);

    /* 发两遍配置，避免模块上电稍慢漏掉第一遍（BAUD 在 RST 后才生效，发两遍无副作用） */
    for (pass = 0U; pass < 2U; pass++)
    {
#if (IMU_USE_0X91 != 0U)
        for (index = 0U; index < IMU_COUNT; index++)
        {
            send_at(s_port[index].handle, cmd_setptl, (uint16_t)(sizeof(cmd_setptl) - 1U));
        }
        HAL_Delay(IMU_AT_CMD_GAP_MS);
#endif

        for (index = 0U; index < IMU_COUNT; index++)
        {
            send_at(s_port[index].handle, cmd_baud, (uint16_t)(sizeof(cmd_baud) - 1U));
        }
        HAL_Delay(IMU_AT_CMD_GAP_MS);

        for (index = 0U; index < IMU_COUNT; index++)
        {
            send_at(s_port[index].handle, cmd_odr, (uint16_t)(sizeof(cmd_odr) - 1U));
        }
        HAL_Delay(IMU_AT_CMD_GAP_MS);
    }

    for (index = 0U; index < IMU_COUNT; index++)
    {
        send_at(s_port[index].handle, cmd_rst, (uint16_t)(sizeof(cmd_rst) - 1U));
    }
    HAL_Delay(IMU_AT_RESET_WAIT_MS);

    for (index = 0U; index < IMU_COUNT; index++)
    {
        set_baud(s_port[index].handle, IMU_FAST_BAUD);
    }
#else
    uint8_t index;

    for (index = 0U; index < IMU_COUNT; index++)
    {
        set_baud(s_port[index].handle, IMU_FAST_BAUD);
    }
#endif
}

/** 启动两路 UART 的 DMA 循环接收 */
void ImuUart_Start(void)
{
    uint8_t index;

    for (index = 0U; index < IMU_COUNT; index++)
    {
        start_receive(&s_port[index]);
    }
}

/** 取走 index 路自上次调用以来收到的字节 */
size_t ImuUart_Read(uint8_t index, uint8_t *buffer, size_t size)
{
    ImuUartPort_t *port;
    UART_HandleTypeDef *handle;
    uint32_t position;
    size_t count = 0U;

    if (index >= IMU_COUNT)
    {
        return 0U;
    }
    port = &s_port[index];
    handle = port->handle;

    /* ORE：DMA 没及时取走数据时置位，清掉后继续收 */
    if (__HAL_UART_GET_FLAG(handle, UART_FLAG_ORE) != 0U)
    {
        port->error_count++;
        __HAL_UART_CLEAR_OREFLAG(handle);
    }

    /* DMA 已写到的位置（循环缓冲里的偏移） */
    position = (IMU_DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(handle->hdmarx)) % IMU_DMA_BUFFER_SIZE;
    while ((port->tail != position) && (count < size))
    {
        buffer[count] = port->buffer[port->tail];
        count++;
        port->tail = (port->tail + 1U) % IMU_DMA_BUFFER_SIZE;
    }

    /* HAL 因 DMA/串口错误停了接收：重启这一路 */
    if ((port->tail == position) && (handle->RxState != HAL_UART_STATE_BUSY_RX))
    {
        port->error_count++;
        start_receive(port);
    }

    return count;
}

/** index 路的 UART 错误计数 */
uint32_t ImuUart_GetErrorCount(uint8_t index)
{
    if (index >= IMU_COUNT)
    {
        return 0U;
    }
    return s_port[index].error_count;
}
