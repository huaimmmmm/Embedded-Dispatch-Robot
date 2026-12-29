#pragma once
#include "io.h"
#include "protocol.h"
#include <deque>
#include <string>

namespace robot
{
// 调度时限单位为毫秒。超时后的业务动作由 Gateway 统一决定。
constexpr int64_t kMcuStatusTimeoutMs = 1500;
constexpr int64_t kCommandTimeoutMs = 700;
constexpr int64_t kStopConfirmationTimeoutMs = 3000;
constexpr int64_t kShutdownTimeoutMs = 3000;
constexpr int64_t kSerialReconnectMs = 1000;
constexpr int64_t kHeartbeatIntervalMs = 500;
constexpr int64_t kFrameTimeoutMs = 250;
constexpr int kPollTimeoutMs = 50;
constexpr size_t kIoByteBudget = 4096;
constexpr size_t kClientLineLimit = 160;
constexpr size_t kUdsQueueLimit = 32;
constexpr size_t kSwitchIdLimit = 80;
constexpr size_t kReceiveBufferSize = 512;

struct Options
{
    std::string uart = "/dev/ttyS1"; // 候选值，部署时必须按板端实际串口传参。
    std::string uds = "/run/robot_gateway.sock";
    unsigned baud = 115200;
    uint16_t port = 9000;
    uint32_t pc_timeout_ms = 5000; // 0 仅关闭 TCP 静默超时，便于终端手动操作。
};

class Gateway
{
  public:
    /**
     * @brief 保存网关配置并初始化帧解析器，资源在 Run 阶段创建
     * @param options 串口、端口及超时等网关运行参数
     * @return 无返回值。
     */
    explicit Gateway(Options options);
    // 描述符与 UDS 路径由本实例独占，禁止复制导致重复关闭。
    Gateway(const Gateway &) = delete;
    Gateway &operator=(const Gateway &) = delete;
    /**
     * @brief 关闭持有的连接、监听器和自管道，仅删除本进程创建的 UDS 路径
     * @return 无返回值。
     */
    ~Gateway();
    /**
     * @brief 初始化并运行 poll 调度循环，将就绪事件交给各连接处理
     * @return 进程退出码，零表示正常结束。
     */
    int Run();

  private:
    enum class State
    {
        SyncWait,
        Idle,
        Starting,
        Running,
        Stopping,
        Done
    };
    /**
     * @brief 返回 Linux 网关当前主状态名称
     * @return 只读名称或当前属性值。
     */
    const char *GetGatewayStateName() const;
    /**
     * @brief 综合 MCU 状态、目标确认和切网锁判断是否允许发车
     * @param now 单调时钟当前毫秒值
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool IsRobotReadyToStart(int64_t now) const;
    /**
     * @brief 检查串口连接及最近状态快照是否仍在有效期内
     * @param now 单调时钟当前毫秒值
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool IsMcuStatusFresh(int64_t now) const;
    /**
     * @brief 记录并排队发送一行终端消息，发送队列满时处理连接丢失
     * @param line 收到或待发送的一行终端文本
     * @return 无返回值。
     */
    void SendLineToClient(const std::string &line);
    /**
     * @brief 输出车辆阶段、就绪原因、距离与历史任务结果
     * @return 无返回值。
     */
    void SendStatusToClient();
    /**
     * @brief 更新主状态并在状态变化时通知终端
     * @param state 待切换的网关主状态
     * @return 无返回值。
     */
    void UpdateGatewayState(State state);
    /**
     * @brief 补充会话号并将完整编码帧加入串口发送队列
     * @param frame 输入帧或待填充的帧对象，调用方持有存储
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool QueueMcuFrame(RobotFrame &frame);
    /**
     * @brief 分配非零请求序号，耗尽时返回零且禁止回绕复用
     * @return 非零新序号，序号耗尽时返回零。
     */
    uint16_t AllocateRequestSequence();
    /**
     * @brief 在没有未完成查询时向 MCU 请求实际状态
     * @return 无返回值。
     */
    void RequestMcuStatus();
    /**
     * @brief 撤销未发送的运动指令并请求停车，等待实际停稳与终态
     * @param reason 停止或拒绝原因码
     * @return 无返回值。
     */
    void RequestRobotStop(uint8_t reason);
    /**
     * @brief 解析终端命令并根据当前状态决定拒绝、查询或下发动作
     * @param line 收到或待发送的一行终端文本
     * @return 无返回值。
     */
    void HandleClientCommand(const std::string &line);
    /**
     * @brief 校验会话及序号后分派应答、状态与主动事件
     * @param frame 输入帧或待填充的帧对象，调用方持有存储
     * @return 无返回值。
     */
    void HandleMcuFrame(const RobotFrame &frame);
    /**
     * @brief 核对 MCU 启动标识、终态凭证及任务状态，更新本地状态机
     * @param status MCU 状态快照
     * @return 无返回值。
     */
    void ApplyMcuStatus(const RobotStatus &status);
    /**
     * @brief 关闭电脑连接并按任务状态请求停车
     * @return 无返回值。
     */
    void HandleClientDisconnect();
    /**
     * @brief 关闭串口并清除失效缓存，转入状态核对与重连
     * @return 无返回值。
     */
    void HandleSerialDisconnect();
    /**
     * @brief 关闭配网连接，切网结果不确定时保留接单限制
     * @return 无返回值。
     */
    void HandleProvisionerDisconnect();
    /**
     * @brief 处理切网申请、完成确认与网络地址更新
     * @param message 单条 UDS 消息文本
     * @return 无返回值。
     */
    void HandleProvisionerMessage(const std::string &message);
    /**
     * @brief 将完整 UDS 回复加入有界消息队列
     * @param message 单条 UDS 消息文本
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool QueueProvisionerReply(const std::string &message);
    /**
     * @brief 推进心跳、重连、动作超时、半帧清理及退出期限
     * @param now 单调时钟当前毫秒值
     * @return 无返回值。
     */
    void ProcessPeriodicTimers(int64_t now);
    /**
     * @brief 创建 TCP、UDS 监听及单实例锁，失败资源由析构释放
     * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
     */
    bool InitializeListeners();
    Options options_;
    int listener_ = -1, client_ = -1, uart_ = -1, uds_listener_ = -1, provisioner_ = -1;
    int signal_pipe_[2]{-1, -1};
    int lock_ = -1;
    bool owns_uds_ = false;
    SendQueue tcp_out_, uart_out_;
    std::deque<std::string> uds_out_;
    std::string tcp_input_;
    RobotParser parser_{};
    RobotStatus status_{};
    RobotTarget requested_target_{};
    State state_ = State::SyncWait;
    uint32_t session_ = 0;
    uint32_t next_seq_ = 1;
    uint16_t query_seq_ = 0, heartbeat_seq_ = 0, event_seq_ = 0;
    uint8_t pending_command_ = 0;
    uint16_t pending_seq_ = 0;
    int64_t pending_deadline_ = 0, query_deadline_ = 0;
    int64_t status_time_ = 0, client_time_ = 0, next_heartbeat_ = 0, next_open_ = 0;
    int64_t quit_deadline_ = 0, stop_deadline_ = 0, last_rx_byte_ = 0;
    bool quitting_ = false, have_status_ = false, target_confirmed_ = false;
    bool stop_sent_ = false;
    bool terminal_latched_ = false, stop_requested_ = false, uncertain_start_ = false;
    bool query_for_pc_ = false;
    bool switch_lock_ = false, network_uncertain_ = false;
    std::string switch_id_, wifi_ip_;
};
} // namespace robot
