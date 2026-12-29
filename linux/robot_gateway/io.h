#pragma once
#include <cstdint>
#include <cstddef>
#include <deque>
#include <vector>
#include <string>

namespace robot
{
constexpr size_t kSendQueueCapacity = 65536;
constexpr size_t kSendByteBudget = 4096;

/**
 * @brief 读取单调时钟的毫秒值，供超时比较使用
 * @return 单调毫秒计数，系统调用失败时返回零。
 */
int64_t GetMonotonicTimeMs();
/**
 * @brief 打开并配置原始模式串口，初始化失败时关闭已打开描述符
 * @param device 串口设备路径
 * @param baud 所需串口波特率
 * @return 成功返回文件描述符，失败返回 -1 并设置 errno。
 */
int OpenNonblockingSerial(const std::string &device, unsigned baud);

// 每条连接独享一个队列。保留部分写入的偏移，禁止重发已写出的前缀。
class SendQueue
{
  public:
    /**
     * @brief 将数据复制到有界发送队列，保留完整消息及部分发送偏移
     * @param data 输入字节缓冲区
     * @param size 有效字节数
     * @param command 协议命令字
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool Append(const uint8_t *data, size_t size, uint8_t command = 0);
    /**
     * @brief 将数据复制到有界发送队列，保留完整消息及部分发送偏移
     * @param text 待发送文本内容
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool Append(const std::string &text);
    /**
     * @brief 按字节预算推进非阻塞发送，EAGAIN 时保留未发送部分
     * @param fd 已打开且配置为非阻塞的文件描述符
     * @param socket 是否通过 socket send 接口发送
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool Flush(int fd, bool socket);

    /**
     * @brief 判断发送队列是否为空，用于决定是否监听 POLLOUT
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool Empty() const
    {
        return packets_.empty();
    }

    /**
     * @brief 清空发送队列并复位待发送字节计数
     * @return 无返回值。
     */
    void Clear();
    /**
     * @brief 移除尚未开始发送的启动和目标指令，保留已经部分发送的帧
     * @return 无返回值。
     */
    void RemoveUnsentMotion();
    /**
     * @brief 移除尚未发送的心跳，避免失联停车后继续续期
     * @return 无返回值。
     */
    void RemoveUnsentHeartbeats();

  private:
    struct Packet
    {
        std::vector<uint8_t> bytes;
        size_t offset;
        uint8_t command;
    };

    std::deque<Packet> packets_;
    size_t bytes_ = 0;
};
} // namespace robot
