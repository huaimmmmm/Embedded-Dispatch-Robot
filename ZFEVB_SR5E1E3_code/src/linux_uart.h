#ifndef ROBOT_LINUX_UART_H
#define ROBOT_LINUX_UART_H
#include "protocol.h"

#define UART_RING_SIZE 512u
#define UART_RING_MASK (UART_RING_SIZE - 1u)
#define LINUX_UART_BAUD_RATE 115200u
#define LINUX_UART_ISR_BYTE_BUDGET 64u
#define LINUX_UART_MAIN_BYTE_BUDGET 192u
#define LINUX_UART_FRAME_TIMEOUT_MS 250u

/* MCU UART3，板端引脚需在实物确认后使用。Linux 侧设备名另行确认。 */
/**
 * @brief 初始化 UART3、环形缓冲区与接收中断
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int LinuxUart_Init(void);
/**
 * @brief 在主循环中限量解析接收字节，完整帧交给任务模块处理
 * @return 无返回值。
 */
void LinuxUart_Process(void);
/**
 * @brief 将完整帧编码后放入中断发送缓冲区，不阻塞等待硬件发送
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int LinuxUart_Send(const RobotFrame *frame);
/**
 * @brief 取走传输错误标志并丢弃受损接收批次，复位解析器
 * @return 返回非零表示取走了一次传输错误，零表示没有记录错误。
 */
int LinuxUart_TakeError(void);
#endif
