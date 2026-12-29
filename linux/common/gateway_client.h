#pragma once

#include <cstdint>
#include <string>

namespace voice
{
constexpr int64_t kPermitTimeoutMs = 1500;
constexpr int64_t kReconnectMs = 1000;
constexpr int64_t kCompletionRetryMs = 1000;

// 仅由配网工作线程访问。SOCK_SEQPACKET 保留消息边界，所有 socket 操作均非阻塞。
class GatewayClient
{
  public:
    enum class Permit
    {
        Pending,
        Allowed,
        Denied
    };
    GatewayClient() = default;
    GatewayClient(const GatewayClient &) = delete;
    GatewayClient &operator=(const GatewayClient &) = delete;
    /**
     * @brief 关闭本对象持有的 UDS 连接
     * @return 无返回值。
     */
    ~GatewayClient();
    /**
     * @brief 非阻塞推进 UDS 连接、许可超时和完成消息重发
     * @param now_ms 单调时钟当前毫秒值
     * @return 无返回值。
     */
    void ProcessEvents(int64_t now_ms);
    /**
     * @brief 在修改 Wi-Fi 配置前申请网关许可，并记录本轮超时
     * @param round 本进程内的配网轮次
     * @param now_ms 单调时钟当前毫秒值
     * @return 无返回值。
     */
    void RequestSwitchPermit(uint32_t round, int64_t now_ms);

    /**
     * @brief 读取本轮切网申请的当前结果
     * @return Pending、Allowed 或 Denied。
     */
    Permit GetSwitchPermit() const
    {
        return permit_;
    }

    /**
     * @brief 缓存切网结果，等待网关确认后才允许下一轮申请
     * @param outcome 本轮配网结果与恢复状态文本
     * @return 无返回值。
     */
    void ReportSwitchOutcome(const std::string &outcome);

    /**
     * @brief 判断是否仍需等待网关确认切网结果
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool HasPendingCompletion() const
    {
        return !completion_.empty();
    }

    /**
     * @brief 判断 UDS 已建立连接且不处于连接等待阶段
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool IsConnected() const
    {
        return fd_ >= 0 && !connecting_;
    }

    /**
     * @brief 读取最近一次网关同步错误
     * @return 计算结果或当前状态值。
     */
    const std::string &GetLastError() const
    {
        return error_;
    }

    /**
     * @brief 更新待发布的 IPv4 地址，由事件驱动发送变化通知
     * @param ipv4 实际 IPv4 地址，未知时为空
     * @return 无返回值。
     */
    void UpdateNetworkAddress(const std::string &ipv4);

  private:
    /**
     * @brief 尝试非阻塞发送一条 UDS 消息，暂时不可写时交给后续驱动重试
     * @param text 待发送文本内容
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool SendPacket(const std::string &text);
    /**
     * @brief 关闭 UDS 连接并撤销本地切网许可，保留待确认的完成消息
     * @return 无返回值。
     */
    void CloseConnection();
    int fd_ = -1;
    bool connecting_ = false;
    bool requesting_ = false;
    bool request_sent_ = false;
    Permit permit_ = Permit::Denied;
    int64_t deadline_ = 0;
    int64_t next_connect_ = 0;
    int64_t next_completion_ = 0;
    std::string request_id_;
    std::string completion_;
    std::string ipv4_;
    std::string published_ip_;
    bool published_ = false;
    std::string error_ = "GATEWAY_OFFLINE";
};
} // namespace voice
