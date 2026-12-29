#include "gateway_client.h"
#include "logger.h"

#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace voice
{

/**
 * @brief 关闭本对象持有的 UDS 连接
 * @return 无返回值。
 */
GatewayClient::~GatewayClient()
{
    CloseConnection();
}

/**
 * @brief 关闭 UDS 连接并撤销本地切网许可，保留待确认的完成消息
 * @return 无返回值。
 */
void GatewayClient::CloseConnection()
{
    if (fd_ >= 0)
    {
        close(fd_);
    }
    fd_ = -1;
    if (error_.empty())
    {
        error_ = "GATEWAY_OFFLINE";
    }
    connecting_ = false;
    published_ = false;
    request_sent_ = false;
    // 连接丢失就撤销本地许可，绝不根据“网关不在”猜测车辆空闲。
    permit_ = Permit::Denied;
}

/**
 * @brief 尝试非阻塞发送一条 UDS 消息，暂时不可写时交给后续驱动重试
 * @param text 待发送文本内容
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool GatewayClient::SendPacket(const std::string &text)
{
    if (!IsConnected())
    {
        return false;
    }
    const ssize_t n = send(fd_, text.data(), text.size(), MSG_NOSIGNAL);
    if (n == static_cast<ssize_t>(text.size()))
    {
        return true;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
    {
        return false;
    }
    error_ = "GATEWAY_OFFLINE";
    CloseConnection();
    return false;
}

/**
 * @brief 在修改 Wi-Fi 配置前申请网关许可，并记录本轮超时
 * @param round 本进程内的配网轮次
 * @param now_ms 单调时钟当前毫秒值
 * @return 无返回值。
 */
void GatewayClient::RequestSwitchPermit(uint32_t round, int64_t now_ms)
{
    if (!completion_.empty() || requesting_ || !IsConnected())
    {
        permit_ = Permit::Denied;
        error_ = completion_.empty() ? "GATEWAY_OFFLINE" : "SYNC_PENDING";
        logger::Log(logger::Level::WARN, "IPC", "Switch denied: %s", error_.c_str());
        return;
    }
    // 单调时间、进程号与轮次共同标识本进程的一次申请。
    request_id_ = std::to_string(getpid()) + "-" + std::to_string(now_ms) + "-" + std::to_string(round);
    requesting_ = true;
    request_sent_ = false;
    permit_ = Permit::Pending;
    deadline_ = now_ms + kPermitTimeoutMs;
    error_.clear();
}

/**
 * @brief 缓存切网结果，等待网关确认后才允许下一轮申请
 * @param outcome 本轮配网结果与恢复状态文本
 * @return 无返回值。
 */
void GatewayClient::ReportSwitchOutcome(const std::string &outcome)
{
    if (request_id_.empty() || !completion_.empty())
    {
        return;
    }
    // 结束消息需要网关应答后才能接收下一次切网申请。
    completion_ = "SWITCH_DONE " + request_id_ + " " + outcome;
    requesting_ = false;
    permit_ = Permit::Denied;
}

/**
 * @brief 更新待发布的 IPv4 地址，由事件驱动发送变化通知
 * @param ipv4 实际 IPv4 地址，未知时为空
 * @return 无返回值。
 */
void GatewayClient::UpdateNetworkAddress(const std::string &ipv4)
{
    ipv4_ = ipv4;
}

/**
 * @brief 非阻塞推进 UDS 连接、许可超时和完成消息重发
 * @param now_ms 单调时钟当前毫秒值
 * @return 无返回值。
 */
void GatewayClient::ProcessEvents(int64_t now_ms)
{
    if (fd_ < 0 && now_ms >= next_connect_)
    {
        next_connect_ = now_ms + kReconnectMs;
        const char *path = std::getenv("ROBOT_GATEWAY_SOCKET");
        if (!path || !*path)
        {
            path = "/run/robot_gateway.sock";
        }
        sockaddr_un address{};
        address.sun_family = AF_UNIX;
        if (std::strlen(path) >= sizeof(address.sun_path))
        {
            error_ = "SOCKET_PATH_LONG";
            return;
        }
        std::strcpy(address.sun_path, path);
        fd_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd_ >= 0 && connect(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0)
        {
            if (errno == EINPROGRESS)
            {
                connecting_ = true;
            }
            else
            {
                error_ = "GATEWAY_OFFLINE";
                CloseConnection();
            }
        }
    }

    if (fd_ >= 0)
    {
        pollfd pfd{fd_, static_cast<short>(POLLIN | (connecting_ ? POLLOUT : 0)), 0};
        const int n = poll(&pfd, 1, 0); // 不占用 GLib 事件循环的等待时间。
        if (n < 0 && errno != EINTR)
        {
            error_ = "GATEWAY_OFFLINE";
            CloseConnection();
        }
        else if (n > 0)
        {
            if (connecting_ && (pfd.revents & POLLOUT))
            {
                int error = 0;
                socklen_t size = sizeof(error);
                if (getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &size) < 0 || error != 0)
                {
                    CloseConnection();
                }
                else
                {
                    connecting_ = false;
                    if (!requesting_ && completion_.empty())
                    {
                        error_.clear();
                    }
                }
            }
            if (fd_ >= 0 && (pfd.revents & POLLIN))
            {
                // 限量读取，避免网关连续发消息挤占蓝牙事件处理。
                for (int i = 0; i < 8; ++i)
                {
                    char data[512];
                    const ssize_t size = recv(fd_, data, sizeof(data), MSG_DONTWAIT | MSG_TRUNC);
                    if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                    {
                        break;
                    }
                    if (size <= 0 || size >= static_cast<ssize_t>(sizeof(data)))
                    {
                        CloseConnection();
                        break;
                    }
                    const std::string msg(data, static_cast<size_t>(size));
                    if (requesting_ && permit_ == Permit::Pending && now_ms < deadline_)
                    {
                        if (msg == "SWITCH_ALLOW " + request_id_)
                        {
                            permit_ = Permit::Allowed;
                        }
                        else if (msg == "SWITCH_BUSY " + request_id_)
                        {
                            error_ = "ROBOT_BUSY";
                            permit_ = Permit::Denied;
                            // 明确拒绝没有取得切网许可，不再生成结束确认往返。
                            requesting_ = false;
                            request_sent_ = false;
                            request_id_.clear();
                            logger::Log(logger::Level::WARN, "IPC", "Switch denied: ROBOT_BUSY");
                        }
                    }
                    if (!completion_.empty() && msg == "SWITCH_DONE_ACK " + request_id_)
                    {
                        completion_.clear();
                        request_id_.clear();
                        error_.clear();
                    }
                }
            }
            if (fd_ >= 0 && (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)))
            {
                error_ = "GATEWAY_OFFLINE";
                CloseConnection();
            }
        }
    }
    if (IsConnected() && !requesting_ && completion_.empty() && error_ == "GATEWAY_OFFLINE")
    {
        error_.clear();
    }
    if (requesting_ && permit_ == Permit::Pending)
    {
        if (now_ms >= deadline_ || !IsConnected())
        {
            error_ = IsConnected() ? "GATEWAY_TIMEOUT" : "GATEWAY_OFFLINE";
            permit_ = Permit::Denied;
            logger::Log(logger::Level::WARN, "IPC", "Switch denied: %s", error_.c_str());
        }
        else if (!request_sent_)
        {
            request_sent_ = SendPacket("SWITCH_REQUEST " + request_id_);
        }
    }
    if (IsConnected() && (!published_ || ipv4_ != published_ip_))
    {
        if (SendPacket("NET_UPDATED " + (ipv4_.empty() ? std::string("-") : ipv4_)))
        {
            published_ = true;
            published_ip_ = ipv4_;
        }
    }
    // 在现有 20 ms 驱动中限速发送完成通知，每秒重发直到确认。
    if (!completion_.empty() && now_ms >= next_completion_)
    {
        next_completion_ = now_ms + kCompletionRetryMs;
        SendPacket(completion_);
    }
}
} // namespace voice
