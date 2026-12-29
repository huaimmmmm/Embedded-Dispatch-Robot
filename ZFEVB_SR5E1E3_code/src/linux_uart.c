#include "robot.h"
#include "linux_uart.h"
#include "mission.h"
#include <string.h>

static uint8_t rx_bytes[UART_RING_SIZE], tx_bytes[UART_RING_SIZE];
static volatile uint16_t rx_head, rx_tail, tx_head, tx_tail;
static volatile uint8_t transport_error;
static RobotParser parser;
static uint32_t last_rx_ms;

/* ISR 只搬字节。TXE 检查后写 TDR，避免逐飞同步发送函数中的等待循环。 */
/**
 * @brief 在 UART3 中断中限量搬运收发字节并记录传输错误
 * @param event 驱动回调事件标识
 * @param ptr 驱动回调上下文
 * @return 无返回值。
 */
static void LinuxUart_Callback(uint32 event, void *ptr)
{
    uint8_t byte;
    unsigned budget = LINUX_UART_ISR_BYTE_BUDGET;
    if (UART3->ISR & UART_ISR_ORE)
    {
        transport_error = 1;
    }
    (void)event;
    (void)ptr;
    while (budget-- && zf_uart_query_byte(UART_3, &byte) == ZF_NO_ERROR)
    {
        const uint16_t next = (uint16_t)((rx_head + 1u) & UART_RING_MASK);
        if (next == rx_tail)
        {
            transport_error = 1;
        }
        else
        {
            rx_bytes[rx_head] = byte;
            __DMB();
            rx_head = next;
        }
    }
    budget = LINUX_UART_ISR_BYTE_BUDGET;
    while (budget-- && tx_tail != tx_head && (UART3->ISR & UART_ISR_TXE_TXFNF))
    {
        UART3->TDR = tx_bytes[tx_tail];
        tx_tail = (uint16_t)((tx_tail + 1u) & UART_RING_MASK);
    }
    if (tx_tail == tx_head)
    {
        zf_uart_set_interrupt_config(UART_3, UART_INTERRUPT_CONFIG_TX_DISABLE);
    }
}

/**
 * @brief 初始化 UART3、环形缓冲区与接收中断
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int LinuxUart_Init(void)
{
    rx_head = rx_tail = tx_head = tx_tail = 0;
    transport_error = 0;
    robot_parser_init(&parser);
    if (zf_uart_init(UART_3, LINUX_UART_BAUD_RATE, UART3_TX_E10, UART3_RX_E9) != ZF_NO_ERROR)
    {
        return 0;
    }
    if (zf_uart_set_interrupt_callback(UART_3, LinuxUart_Callback, NULL) != ZF_NO_ERROR)
    {
        return 0;
    }
    if (zf_uart_set_interrupt_config(UART_3, UART_INTERRUPT_CONFIG_RX_ENABLE) != ZF_NO_ERROR)
    {
        return 0;
    }
    return 1;
}

/**
 * @brief 将完整帧编码后放入中断发送缓冲区，不阻塞等待硬件发送
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int LinuxUart_Send(const RobotFrame *frame)
{
    uint8_t bytes[ROBOT_FRAME_MAX];
    const size_t size = robot_frame_encode(frame, bytes, sizeof(bytes));
    size_t i;
    uint32_t irq;
    if (!size)
    {
        return 0;
    }
    irq = __get_PRIMASK();
    __disable_irq();
    if (((tx_tail - tx_head - 1u) & UART_RING_MASK) < size)
    {
        transport_error = 1;
        __set_PRIMASK(irq);
        return 0;
    }
    for (i = 0; i < size; ++i)
    {
        tx_bytes[tx_head] = bytes[i];
        tx_head = (uint16_t)((tx_head + 1u) & UART_RING_MASK);
    }
    __DMB();
    zf_uart_set_interrupt_config(UART_3, UART_INTERRUPT_CONFIG_TX_ENABLE);
    __set_PRIMASK(irq);
    return 1;
}

/**
 * @brief 取走传输错误标志并丢弃受损接收批次，复位解析器
 * @return 返回非零表示取走了一次传输错误，零表示没有记录错误。
 */
int LinuxUart_TakeError(void)
{
    const uint32_t irq = __get_PRIMASK();
    int error;
    __disable_irq();
    error = transport_error;
    transport_error = 0;
    if (error)
    {
        rx_tail = rx_head; /* 字节已经丢失，丢弃本批输入，等待下一条完整帧。 */
    }
    __set_PRIMASK(irq);
    if (error)
    {
        robot_parser_init(&parser);
    }
    return error;
}

/**
 * @brief 在主循环中限量解析接收字节，完整帧交给任务模块处理
 * @return 无返回值。
 */
void LinuxUart_Process(void)
{
    unsigned budget = LINUX_UART_MAIN_BYTE_BUDGET;
    /* 错误留给 Mission_BeforeControl 按当前阶段处理，禁止继续执行受损批次。 */
    if (transport_error)
    {
        return;
    }
    if (parser.size && (uint32_t)(Mission_NowMs() - last_rx_ms) > LINUX_UART_FRAME_TIMEOUT_MS)
    {
        robot_parser_init(&parser);
    }
    while (budget-- && rx_tail != rx_head)
    {
        RobotFrame frame;
        uint8_t byte;
        const uint32_t irq = __get_PRIMASK();
        if (transport_error)
        {
            break;
        }
        __disable_irq();
        byte = rx_bytes[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1u) & UART_RING_MASK);
        __set_PRIMASK(irq);
        last_rx_ms = Mission_NowMs();
        if (robot_parser_feed(&parser, byte, &frame))
        {
            Mission_HandleFrame(&frame);
        }
    }
}
