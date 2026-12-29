#include "io.h"
#include "protocol.h"
#include <cerrno>
#include <fcntl.h>
#include <sys/socket.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

namespace robot
{
/**
 * @brief 读取单调时钟的毫秒值，供超时比较使用
 * @return 单调毫秒计数，系统调用失败时返回零。
 */
int64_t GetMonotonicTimeMs()
{
    timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
    {
        return 0;
    }
    return static_cast<int64_t>(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
}

/**
 * @brief 打开并配置原始模式串口，初始化失败时关闭已打开描述符
 * @param path 串口设备路径
 * @param baud 所需串口波特率
 * @return 成功返回文件描述符，失败返回 -1 并设置 errno。
 */
int OpenNonblockingSerial(const std::string &path, unsigned baud)
{
    speed_t speed;
    switch (baud)
    {
    case 9600:
        speed = B9600;
        break;
    case 57600:
        speed = B57600;
        break;
    case 115200:
        speed = B115200;
        break;
    case 230400:
        speed = B230400;
        break;
    case 460800:
        speed = B460800;
        break;
    default:
        errno = EINVAL;
        return -1;
    }
    const int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
    {
        return -1;
    }
    termios t{};
    if (tcgetattr(fd, &t) < 0)
    {
        close(fd);
        return -1;
    }
    cfmakeraw(&t);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS | CSIZE);
    t.c_cflag |= CS8;
    // VMIN=1 配合 O_NONBLOCK，使暂时无数据返回 EAGAIN，而非被误当作 EOF。
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;
    if (cfsetispeed(&t, speed) < 0 || cfsetospeed(&t, speed) < 0 || tcsetattr(fd, TCSANOW, &t) < 0)
    {
        close(fd);
        return -1;
    }
    return fd;
}

/**
 * @brief 将数据复制到有界发送队列，保留完整消息及部分发送偏移
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @param n 本次处理的字节数量
 * @param cmd 协议命令字
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool SendQueue::Append(const uint8_t *p, size_t n, uint8_t cmd)
{
    if (!p || !n || n > kSendQueueCapacity || bytes_ > kSendQueueCapacity - n)
    {
        return false;
    }
    packets_.push_back({std::vector<uint8_t>(p, p + n), 0, cmd});
    bytes_ += n;
    return true;
}

/**
 * @brief 将数据复制到有界发送队列，保留完整消息及部分发送偏移
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool SendQueue::Append(const std::string &s)
{
    return Append(reinterpret_cast<const uint8_t *>(s.data()), s.size());
}

/**
 * @brief 按字节预算推进非阻塞发送，EAGAIN 时保留未发送部分
 * @param fd 已打开且配置为非阻塞的文件描述符
 * @param socket 是否通过 socket send 接口发送
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool SendQueue::Flush(int fd, bool socket)
{
    size_t budget = kSendByteBudget;
    while (!packets_.empty() && budget)
    {
        auto &p = packets_.front();
        const size_t left = p.bytes.size() - p.offset;
        const size_t wanted = left < budget ? left : budget;
        const ssize_t n = socket ? send(fd, p.bytes.data() + p.offset, wanted, MSG_NOSIGNAL)
                                 : write(fd, p.bytes.data() + p.offset, wanted);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                return true;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK)
            {
                return true;
            }
            return false;
        }
        if (n == 0)
        {
            return false;
        }
        p.offset += static_cast<size_t>(n);
        bytes_ -= static_cast<size_t>(n);
        budget -= static_cast<size_t>(n);
        if (p.offset == p.bytes.size())
        {
            packets_.pop_front();
        }
    }
    return true;
}

/**
 * @brief 清空发送队列并复位待发送字节计数
 * @return 无返回值。
 */
void SendQueue::Clear()
{
    packets_.clear();
    bytes_ = 0;
}

/**
 * @brief 移除尚未开始发送的启动和目标指令，保留已经部分发送的帧
 * @return 无返回值。
 */
void SendQueue::RemoveUnsentMotion()
{
    for (auto i = packets_.begin(); i != packets_.end();)
    {
        if (i->offset == 0 && (i->command == ROBOT_START || i->command == ROBOT_SET_TARGET))
        {
            bytes_ -= i->bytes.size();
            i = packets_.erase(i);
        }
        else
        {
            ++i;
        }
    }
}

/**
 * @brief 移除尚未发送的心跳，避免失联停车后继续续期
 * @return 无返回值。
 */
void SendQueue::RemoveUnsentHeartbeats()
{
    for (auto i = packets_.begin(); i != packets_.end();)
    {
        if (i->offset == 0 && i->command == ROBOT_HEARTBEAT)
        {
            bytes_ -= i->bytes.size();
            i = packets_.erase(i);
        }
        else
        {
            ++i;
        }
    }
}
} // namespace robot
