#include "gateway.h"
#include "tcp_protocol.h"
#include "logger.h"
#include <cerrno>
#include <cstring>
#include <cstdio>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <sstream>

namespace robot
{
namespace
{
volatile sig_atomic_t stop_signal = 0;
volatile sig_atomic_t signal_write_fd = -1;

/**
 * @brief 保存退出标志并写自管道唤醒 poll，保持 errno 且不执行资源释放
 * @return 无返回值。
 */
void HandleTerminationSignal(int)
{
    const int saved = errno;
    stop_signal = 1;
    if (signal_write_fd >= 0)
    {
        const uint8_t b = 1;
        const ssize_t n = write(signal_write_fd, &b, 1);
        (void)n;
    }
    errno = saved;
}

/**
 * @brief 判断 MCU 是否处于导航到核验之间的任务阶段
 * @param stage MCU 业务阶段码
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool IsMotionStage(uint8_t stage)
{
    return stage >= ROBOT_NAVIGATION && stage <= ROBOT_VERIFYING;
}

/**
 * @brief 将 MCU 阶段码转换为终端可读文本
 * @param stage MCU 业务阶段码
 * @return 只读名称或当前属性值。
 */
const char *GetMcuStageName(uint8_t stage)
{
    static const char *names[] = {"IDLE",      "NAVIGATION", "VISUAL_SEARCH", "VISUAL_APPROACH", "PARKING",
                                  "VERIFYING", "COMPLETED",  "STOPPING",      "FAULT",           "TEACHING"};
    return stage <= ROBOT_TEACHING ? names[stage] : "UNKNOWN";
}

/**
 * @brief 检查配网请求标识的长度及允许字符
 * @param id 本轮切网请求标识
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool IsSwitchRequestIdValid(const std::string &id)
{
    if (id.empty() || id.size() > kSwitchIdLimit)
    {
        return false;
    }
    for (char c : id)
    {
        if ((c < '0' || c > '9') && c != '-')
        {
            return false;
        }
    }
    return true;
}
} // namespace

/**
 * @brief 保存网关配置并初始化帧解析器，资源在 Run 阶段创建
 * @param options 串口、端口及超时等网关运行参数
 * @return 无返回值。
 */
Gateway::Gateway(Options options) : options_(options)
{
    robot_parser_init(&parser_);
}

/**
 * @brief 关闭持有的连接、监听器和自管道，仅删除本进程创建的 UDS 路径
 * @return 无返回值。
 */
Gateway::~Gateway()
{
    signal_write_fd = -1;
    for (int fd : {client_, uart_, provisioner_, listener_, uds_listener_, signal_pipe_[0], signal_pipe_[1]})
    {
        if (fd >= 0)
        {
            close(fd);
        }
    }
    if (owns_uds_)
    {
        unlink(options_.uds.c_str());
    }
    if (lock_ >= 0)
    {
        close(lock_);
    }
}

/**
 * @brief 返回 Linux 网关当前主状态名称
 * @return 只读名称或当前属性值。
 */
const char *Gateway::GetGatewayStateName() const
{
    switch (state_)
    {
    case State::SyncWait:
        return "SYNC_WAIT";
    case State::Idle:
        return "IDLE";
    case State::Starting:
        return "STARTING";
    case State::Running:
        return "RUNNING";
    case State::Stopping:
        return "STOPPING";
    case State::Done:
        return "DONE";
    }
    return "SYNC_WAIT";
}

/**
 * @brief 检查串口连接及最近状态快照是否仍在有效期内
 * @param now 单调时钟当前毫秒值
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Gateway::IsMcuStatusFresh(int64_t now) const
{
    return uart_ >= 0 && have_status_ && now - status_time_ < kMcuStatusTimeoutMs;
}

/**
 * @brief 综合 MCU 状态、目标确认和切网锁判断是否允许发车
 * @param now 单调时钟当前毫秒值
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Gateway::IsRobotReadyToStart(int64_t now) const
{
    return IsMcuStatusFresh(now) && state_ == State::Idle && !quitting_ && !switch_lock_ &&
           !network_uncertain_ && !pending_command_ && !stop_requested_ && !terminal_latched_ &&
           target_confirmed_ && status_.stage == ROBOT_IDLE && status_.ready_mask == ROBOT_READY_ALL &&
           status_.satellites > 4 && (status_.flags & ROBOT_FLAG_STOPPED) &&
           status_.fault == ROBOT_FAULT_NONE;
}

/**
 * @brief 记录并排队发送一行终端消息，发送队列满时处理连接丢失
 * @param line 收到或待发送的一行终端文本
 * @return 无返回值。
 */
void Gateway::SendLineToClient(const std::string &line)
{
    logger::Log(logger::Level::INFO, "GATEWAY", "%s", line.c_str());
    if (client_ >= 0 && !tcp_out_.Append(line + "\n"))
    {
        HandleClientDisconnect();
    }
}

/**
 * @brief 更新主状态并在状态变化时通知终端
 * @param state 待切换的网关主状态
 * @return 无返回值。
 */
void Gateway::UpdateGatewayState(State state)
{
    if (state_ == state)
    {
        return;
    }
    state_ = state;
    SendLineToClient(std::string("[EVENT] STATE=") + GetGatewayStateName());
}

/**
 * @brief 输出车辆阶段、就绪原因、距离与历史任务结果
 * @return 无返回值。
 */
void Gateway::SendStatusToClient()
{
    const bool fresh = IsMcuStatusFresh(GetMonotonicTimeMs());
    std::string reason;
    if (!fresh)
    {
        reason = "MCU_OFFLINE_OR_STALE";
    }
    else if (switch_lock_ || network_uncertain_)
    {
        reason = "NETWORK_SWITCH_OR_UNKNOWN";
    }
    else if (state_ != State::Idle || terminal_latched_ || stop_requested_)
    {
        reason = "TASK_NOT_IDLE";
    }
    else if (pending_command_)
    {
        reason = "COMMAND_PENDING";
    }
    else if (!target_confirmed_)
    {
        reason = "TARGET_NOT_CONFIRMED";
    }

    const struct
    {
        uint8_t mask;
        const char *text;
    } conditions[] = {{ROBOT_READY_TARGET, "NO_TARGET"},
                      {ROBOT_READY_GNSS, "GNSS_INVALID"},
                      {ROBOT_READY_SATELLITES, "SATELLITES_LOW"},
                      {ROBOT_READY_STOPPED, "NOT_STOPPED"},
                      {ROBOT_READY_NO_FAULT, "FAULT_PRESENT"}};

    if (have_status_)
    {
        for (const auto &c : conditions)
        {
            if (!(status_.ready_mask & c.mask))
            {
                if (!reason.empty())
                {
                    reason += ",";
                }
                reason += c.text;
            }
        }
    }
    if (have_status_ &&
        (!(status_.flags & ROBOT_FLAG_STOPPED) || status_.fault != 0 || status_.stage != ROBOT_IDLE))
    {
        if (reason.empty())
        {
            reason = "MCU_NOT_IDLE_STOPPED_OR_HEALTHY";
        }
    }
    if (reason.empty() && quitting_)
    {
        reason = "SHUTDOWN";
    }
    std::ostringstream s;
    s << "[STATUS] STATE=" << GetGatewayStateName()
      << " READY=" << (IsRobotReadyToStart(GetMonotonicTimeMs()) ? "YES" : "NO")
      << " FRESH=" << (fresh ? "YES" : "NO") << " REASON=" << (reason.empty() ? "NONE" : reason);
    if (have_status_)
    {
        s << " STAGE=" << GetMcuStageName(status_.stage) << " SATS=" << unsigned(status_.satellites)
          << " FAULT=" << unsigned(status_.fault) << " MASK=" << unsigned(status_.ready_mask)
          << " LAT_E5=" << status_.lat_e5 << " LON_E5=" << status_.lon_e5 << " DISTANCE_DM=";
        if (status_.distance_dm == ROBOT_DISTANCE_INVALID)
        {
            s << "NA";
        }
        else
        {
            s << status_.distance_dm;
        }
        s << " VISUAL_CM=";
        if (status_.visual_cm == ROBOT_DISTANCE_INVALID)
        {
            s << "NA";
        }
        else
        {
            s << status_.visual_cm;
        }
        s << " STOPPED=" << ((status_.flags & ROBOT_FLAG_STOPPED) ? 1 : 0)
          << " OUTCOME=" << unsigned(status_.outcome)
          << " LED_EXECUTED=" << ((status_.flags & ROBOT_FLAG_LED_EXECUTED) ? 1 : 0)
          << " AGE_MS=" << GetMonotonicTimeMs() - status_time_;
    }
    SendLineToClient(s.str());
}

/**
 * @brief 分配非零请求序号，耗尽时返回零且禁止回绕复用
 * @return 非零新序号，序号耗尽时返回零。
 */
uint16_t Gateway::AllocateRequestSequence()
{
    if (next_seq_ > 65535)
    {
        SendLineToClient("[ERROR] SEQUENCE_EXHAUSTED restart experiment");
        return 0;
    }
    return static_cast<uint16_t>(next_seq_++);
}

/**
 * @brief 补充会话号并将完整编码帧加入串口发送队列
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Gateway::QueueMcuFrame(RobotFrame &frame)
{
    uint8_t bytes[ROBOT_FRAME_MAX];
    frame.session = session_;
    const size_t size = robot_frame_encode(&frame, bytes, sizeof(bytes));
    if (uart_ < 0 || !size)
    {
        return false;
    }
    if (!uart_out_.Append(bytes, size, frame.command))
    {
        HandleSerialDisconnect();
        return false;
    }
    return true;
}

/**
 * @brief 在没有未完成查询时向 MCU 请求实际状态
 * @return 无返回值。
 */
void Gateway::RequestMcuStatus()
{
    if (uart_ < 0 || query_seq_)
    {
        return;
    }
    RobotFrame f{};
    const uint16_t seq = AllocateRequestSequence();
    if (robot_pack_request(&f, ROBOT_QUERY, seq, 0) && QueueMcuFrame(f))
    {
        query_seq_ = seq;
        query_deadline_ = GetMonotonicTimeMs() + kCommandTimeoutMs;
    }
}

/**
 * @brief 撤销未发送的运动指令并请求停车，等待实际停稳与终态
 * @param reason 停止或拒绝原因码
 * @return 无返回值。
 */
void Gateway::RequestRobotStop(uint8_t reason)
{
    if (terminal_latched_)
    {
        SendLineToClient("[INFO] Already terminal; use STATUS");
        return;
    }
    stop_requested_ = true;
    target_confirmed_ = false;
    uncertain_start_ = false;
    uart_out_.RemoveUnsentMotion();
    UpdateGatewayState(State::Stopping);
    if (stop_sent_)
    {
        return;
    }
    pending_command_ = 0;
    RobotFrame f{};
    const uint16_t seq = AllocateRequestSequence();
    if (robot_pack_request(&f, ROBOT_STOP, seq, reason) && QueueMcuFrame(f))
    {
        stop_sent_ = true;
        pending_command_ = ROBOT_STOP;
        pending_seq_ = seq;
        pending_deadline_ = GetMonotonicTimeMs() + kCommandTimeoutMs;
        stop_deadline_ = GetMonotonicTimeMs() + kStopConfirmationTimeoutMs;
    }
    else
    {
        UpdateGatewayState(State::SyncWait);
    }
}

/**
 * @brief 解析终端命令并根据当前状态决定拒绝、查询或下发动作
 * @param line 收到或待发送的一行终端文本
 * @return 无返回值。
 */
void Gateway::HandleClientCommand(const std::string &line)
{
    const UserRequest request = ParseCommand(line);
    if (request.command == UserCommand::Ping)
    {
        SendLineToClient("PONG");
        return;
    }
    if (request.command == UserCommand::Status)
    {
        if (uart_ >= 0)
        {
            query_for_pc_ = true;
            RequestMcuStatus();
            SendLineToClient("[INFO] Querying MCU");
        }
        else
        {
            SendStatusToClient();
        }
        return;
    }
    if (request.command == UserCommand::Stop)
    {
        RequestRobotStop(ROBOT_STOP_USER);
        return;
    }
    if (request.command == UserCommand::Invalid)
    {
        SendLineToClient("[ERROR] Commands: STATUS | SET_TARGET <lat> <lon> | START | STOP | PING");
        return;
    }
    if (request.command == UserCommand::Start && state_ == State::Running)
    {
        SendLineToClient("[INFO] Already running; START not repeated");
        return;
    }
    if (state_ != State::Idle || !IsMcuStatusFresh(GetMonotonicTimeMs()) || pending_command_ ||
        switch_lock_ || network_uncertain_ || quitting_ || terminal_latched_ || stop_requested_)
    {
        SendLineToClient("[ERROR] BUSY_OR_NOT_SYNCHRONIZED");
        return;
    }
    if (request.command == UserCommand::Start && !IsRobotReadyToStart(GetMonotonicTimeMs()))
    {
        SendStatusToClient();
        return;
    }
    if (request.command == UserCommand::SetTarget &&
        (!(status_.flags & ROBOT_FLAG_STOPPED) || status_.stage != ROBOT_IDLE))
    {
        SendLineToClient("[ERROR] VEHICLE_NOT_STOPPED_IDLE");
        return;
    }
    RobotFrame f{};
    const uint16_t seq = AllocateRequestSequence();
    const uint8_t cmd = request.command == UserCommand::SetTarget ? ROBOT_SET_TARGET : ROBOT_START;
    const bool valid = cmd == ROBOT_SET_TARGET
                           ? robot_pack_target(&f, seq, &request.target)
                           /**
                            * @brief 构造启动、停止、查询或心跳请求，停止请求携带原因
                            * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
                            */
                           : robot_pack_request(&f, cmd, seq, 0);
    if (!valid || !QueueMcuFrame(f))
    {
        SendLineToClient("[ERROR] UART_SEND_FAILED");
        return;
    }
    pending_command_ = cmd;
    pending_seq_ = seq;
    pending_deadline_ = GetMonotonicTimeMs() + kCommandTimeoutMs;
    if (cmd == ROBOT_SET_TARGET)
    {
        requested_target_ = request.target;
        target_confirmed_ = false;
    }
    else
    {
        UpdateGatewayState(State::Starting);
    }
    SendLineToClient("[INFO] Command queued; awaiting MCU ACK");
}

/**
 * @brief 核对 MCU 启动标识、终态凭证及任务状态，更新本地状态机
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 无返回值。
 */
void Gateway::ApplyMcuStatus(const RobotStatus &s)
{
    const bool was_ready = IsRobotReadyToStart(GetMonotonicTimeMs());
    const bool reboot = status_.boot_id != 0 && s.boot_id != status_.boot_id;
    if (reboot)
    {
        pending_command_ = 0;
        target_confirmed_ = false;
        event_seq_ = 0;
        SendLineToClient("[ERROR] MCU_RESTARTED; experiment requires reconciliation");
        stop_requested_ = true;
        stop_sent_ = false;
    }
    const uint8_t old_stage = status_.stage;
    status_ = s;
    have_status_ = true;
    status_time_ = GetMonotonicTimeMs();
    if (s.flags & ROBOT_FLAG_TERMINAL)
    {
        const bool stopped = (s.flags & ROBOT_FLAG_STOPPED) != 0;
        const bool valid = s.outcome != ROBOT_OUTCOME_NONE && stopped &&
                           (s.outcome != ROBOT_SUCCESS || ((s.flags & ROBOT_FLAG_LED_EXECUTED) &&
                                                           s.stage == ROBOT_COMPLETED && s.fault == 0));
        if (!valid)
        {
            RequestRobotStop(ROBOT_STOP_FAULT);
            UpdateGatewayState(State::SyncWait);
            SendLineToClient("[ERROR] TERMINAL_EVIDENCE_INCOMPLETE");
            return;
        }
        if (!terminal_latched_)
        {
            terminal_latched_ = true;
            pending_command_ = 0;
            stop_requested_ = true;
            UpdateGatewayState(State::Done);
            SendLineToClient(std::string("[EVENT] RESULT=") + (s.outcome == ROBOT_SUCCESS     ? "SUCCESS"
                                                               : s.outcome == ROBOT_CANCELLED ? "CANCELLED"
                                                                                              : "FAILED"));
        }
        return;
    }
    if (terminal_latched_)
    {
        UpdateGatewayState(State::Done);
        return;
    }
    if (stop_requested_)
    {
        if (!stop_sent_ && uart_ >= 0)
        {
            RequestRobotStop(ROBOT_STOP_LINK_LOST);
        }
    }
    else if (s.stage == ROBOT_FAULT || s.fault)
    {
        RequestRobotStop(ROBOT_STOP_FAULT);
    }
    else if (IsMotionStage(s.stage))
    {
        // 初次同步发现已有运动时，不自动接管继续行驶。
        if (client_ < 0 || (state_ != State::Starting && state_ != State::Running && !uncertain_start_))
        {
            RequestRobotStop(ROBOT_STOP_LINK_LOST);
        }
        else
        {
            pending_command_ = 0;
            uncertain_start_ = false;
            UpdateGatewayState(State::Running);
        }
    }
    else if (s.stage == ROBOT_IDLE && (s.flags & ROBOT_FLAG_STOPPED) && !pending_command_ &&
             !uncertain_start_)
    {
        UpdateGatewayState(State::Idle);
    }
    if (was_ready != IsRobotReadyToStart(GetMonotonicTimeMs()))
    {
        SendLineToClient(std::string("[EVENT] READY=") +
                         (IsRobotReadyToStart(GetMonotonicTimeMs()) ? "YES" : "NO"));
    }
    if (old_stage != s.stage)
    {
        SendLineToClient(std::string("[EVENT] STAGE=") + GetMcuStageName(s.stage));
    }
}

/**
 * @brief 校验会话及序号后分派应答、状态与主动事件
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @return 无返回值。
 */
void Gateway::HandleMcuFrame(const RobotFrame &f)
{
    if (f.session != session_)
    {
        return;
    }
    RobotStatus snapshot{};
    RobotAck ack{};
    if (f.command == ROBOT_ACK)
    {
        if (!robot_unpack_ack(&f, &ack) || f.seq != pending_seq_ || ack.command != pending_command_)
        {
            return;
        }
        const uint8_t cmd = pending_command_;
        pending_command_ = 0;
        if (!ack.accepted)
        {
            SendLineToClient("[ERROR] MCU_REJECTED reason=" + std::to_string(ack.reason));
            if (cmd == ROBOT_START)
            {
                uncertain_start_ = false;
                UpdateGatewayState(State::SyncWait);
            }
            if (cmd == ROBOT_STOP)
            {
                UpdateGatewayState(State::SyncWait);
            }
            RequestMcuStatus();
            return;
        }
        if (cmd == ROBOT_SET_TARGET)
        {
            // ACK 只说明命令接受，完整目标回读一致后才确认。
            target_confirmed_ = false;
            pending_command_ = ROBOT_SET_TARGET;
            pending_deadline_ = GetMonotonicTimeMs() + kCommandTimeoutMs;
            SendLineToClient("[ACK] SET_TARGET accepted; reading back coordinates");
            RequestMcuStatus();
        }
        else if (cmd == ROBOT_START)
        {
            UpdateGatewayState(State::Running);
            SendLineToClient("[ACK] Mission accepted");
            RequestMcuStatus();
        }
        else
        {
            UpdateGatewayState(State::Stopping);
            SendLineToClient("[ACK] STOP accepted; awaiting stopped terminal result");
            RequestMcuStatus();
        }
        return;
    }
    if (!robot_unpack_status(&f, &snapshot))
    {
        return;
    }
    if (f.command == ROBOT_STATUS)
    {
        if (f.seq != query_seq_)
        {
            return;
        }
        query_seq_ = 0;
    }
    else if (f.command == ROBOT_HEARTBEAT_ACK)
    {
        if (f.seq != heartbeat_seq_)
        {
            return;
        }
    }
    else if (f.command == ROBOT_STAGE_EVENT || f.command == ROBOT_RESULT)
    {
        if (status_.boot_id != 0 && snapshot.boot_id == status_.boot_id && f.seq <= event_seq_)
        {
            return;
        }
        event_seq_ = f.seq;
    }
    else
    {
        return;
    }
    if (pending_command_ == ROBOT_SET_TARGET && snapshot.stage == ROBOT_IDLE &&
        (snapshot.ready_mask & ROBOT_READY_TARGET) && snapshot.lat_e5 == requested_target_.lat_e5 &&
        snapshot.lon_e5 == requested_target_.lon_e5)
    {
        target_confirmed_ = true;
        pending_command_ = 0;
        SendLineToClient("[ACK] Target OK");
    }
    ApplyMcuStatus(snapshot);
    if (query_for_pc_ && f.command == ROBOT_STATUS)
    {
        query_for_pc_ = false;
        SendStatusToClient();
    }
}

/**
 * @brief 关闭电脑连接并按任务状态请求停车
 * @return 无返回值。
 */
void Gateway::HandleClientDisconnect()
{
    if (client_ >= 0)
    {
        close(client_);
    }
    client_ = -1;
    tcp_out_.Clear();
    tcp_input_.clear();
    query_for_pc_ = false;
    if (state_ == State::Starting || state_ == State::Running || pending_command_ == ROBOT_START)
    {
        RequestRobotStop(ROBOT_STOP_PC_LOST);
    }
}

/**
 * @brief 关闭串口并清除失效缓存，转入状态核对与重连
 * @return 无返回值。
 */
void Gateway::HandleSerialDisconnect()
{
    if (uart_ >= 0)
    {
        close(uart_);
    }
    uart_ = -1;
    uart_out_.Clear();
    robot_parser_init(&parser_);
    query_seq_ = 0;
    have_status_ = false;
    target_confirmed_ = false;
    if (state_ == State::Starting || state_ == State::Running || state_ == State::Stopping)
    {
        stop_requested_ = true;
    }
    pending_command_ = 0;
    stop_sent_ = false;
    if (!terminal_latched_)
    {
        UpdateGatewayState(State::SyncWait);
    }
    SendLineToClient("[ERROR] UART_OFFLINE");
}

/**
 * @brief 关闭配网连接，切网结果不确定时保留接单限制
 * @return 无返回值。
 */
void Gateway::HandleProvisionerDisconnect()
{
    if (provisioner_ >= 0)
    {
        close(provisioner_);
    }
    provisioner_ = -1;
    uds_out_.clear();
    if (switch_lock_)
    {
        network_uncertain_ = true;
    }
}

/**
 * @brief 将完整 UDS 回复加入有界消息队列
 * @param message 单条 UDS 消息文本
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Gateway::QueueProvisionerReply(const std::string &message)
{
    if (provisioner_ < 0)
    {
        return false;
    }
    if (uds_out_.size() >= kUdsQueueLimit)
    {
        HandleProvisionerDisconnect();
        return false;
    }
    uds_out_.push_back(message);
    return true;
}

/**
 * @brief 处理切网申请、完成确认与网络地址更新
 * @param message 单条 UDS 消息文本
 * @return 无返回值。
 */
void Gateway::HandleProvisionerMessage(const std::string &message)
{
    std::istringstream in(message);
    std::string cmd, id, extra;
    in >> cmd >> id;
    if (cmd == "NET_UPDATED")
    {
        if (in >> extra)
        {
            return;
        }
        // 通知只更新地址快照。执行中被动掉网仍通过 TCP 心跳触发停止。
        wifi_ip_ = id;
        return;
    }
    if (!IsSwitchRequestIdValid(id))
    {
        return;
    }
    if (cmd == "SWITCH_REQUEST")
    {
        if (in >> extra)
        {
            return;
        }
        if (switch_lock_ && switch_id_ == id && !network_uncertain_)
        {
            QueueProvisionerReply("SWITCH_ALLOW " + id);
            return;
        }
        if (state_ == State::Idle && IsMcuStatusFresh(GetMonotonicTimeMs()) &&
            (status_.flags & ROBOT_FLAG_STOPPED) && !pending_command_ && !switch_lock_ &&
            !network_uncertain_ && !quitting_ && !terminal_latched_ && !stop_requested_ &&
            status_.fault == ROBOT_FAULT_NONE)
        {
            switch_lock_ = true;
            switch_id_ = id;
            QueueProvisionerReply("SWITCH_ALLOW " + id);
            SendLineToClient("[INFO] Network switch reserved; task submission paused");
        }
        else
        {
            QueueProvisionerReply("SWITCH_BUSY " + id);
        }
    }
    else if (cmd == "SWITCH_DONE")
    {
        int result = -1, recovery = -1;
        if (!(in >> result >> recovery) || (in >> extra) || result < 0 || result > 8 || recovery < 0 ||
            recovery > 4)
        {
            return;
        }
        if (switch_lock_ && switch_id_ == id)
        {
            switch_lock_ = false;
            switch_id_.clear();
            network_uncertain_ = recovery == 3 || result == 7 || result == 4;
            // 主动切网已经使控制连接失效，交给终端使用新地址重连。
            HandleClientDisconnect();
        }
        // 未持有此 id 的锁时可确认已登记，但绝不能释放其他轮次的锁。
        QueueProvisionerReply("SWITCH_DONE_ACK " + id);
    }
}

/**
 * @brief 创建 TCP、UDS 监听及单实例锁，失败资源由析构释放
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Gateway::InitializeListeners()
{
    lock_ = open((options_.uds + ".lock").c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if (lock_ < 0 || flock(lock_, LOCK_EX | LOCK_NB) < 0)
    {
        return false;
    }
    struct stat st{};
    if (lstat(options_.uds.c_str(), &st) == 0)
    {
        if (!S_ISSOCK(st.st_mode) || unlink(options_.uds.c_str()) < 0)
        {
            return false;
        }
    }
    else if (errno != ENOENT)
    {
        return false;
    }
    uds_listener_ = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    sockaddr_un local{};
    local.sun_family = AF_UNIX;
    if (options_.uds.size() >= sizeof(local.sun_path) || uds_listener_ < 0)
    {
        return false;
    }
    std::strcpy(local.sun_path, options_.uds.c_str());
    if (bind(uds_listener_, reinterpret_cast<sockaddr *>(&local), sizeof(local)) < 0)
    {
        return false;
    }
    owns_uds_ = true;
    if (chmod(options_.uds.c_str(), 0600) < 0 || listen(uds_listener_, 2) < 0)
    {
        return false;
    }
    listener_ = socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listener_ < 0)
    {
        return false;
    }
    const int yes = 1;
    setsockopt(listener_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(options_.port);
    return bind(listener_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0 &&
           listen(listener_, 2) == 0;
}

/**
 * @brief 推进心跳、重连、动作超时、半帧清理及退出期限
 * @param now 单调时钟当前毫秒值
 * @return 无返回值。
 */
void Gateway::ProcessPeriodicTimers(int64_t now)
{
    if (stop_signal && !quitting_)
    {
        quitting_ = true;
        quit_deadline_ = now + kShutdownTimeoutMs;
        if (!terminal_latched_ && (state_ != State::Idle || !IsMcuStatusFresh(now)))
        {
            RequestRobotStop(ROBOT_STOP_GATEWAY_EXIT);
        }
    }
    if (uart_ < 0 && !quitting_ && now >= next_open_)
    {
        next_open_ = now + kSerialReconnectMs;
        uart_ = OpenNonblockingSerial(options_.uart, options_.baud);
        if (uart_ >= 0)
        {
            robot_parser_init(&parser_);
            RequestMcuStatus();
        }
    }
    if (query_seq_ && now >= query_deadline_)
    {
        query_seq_ = 0;
        if (query_for_pc_)
        {
            query_for_pc_ = false;
            SendLineToClient("[ERROR] STATUS_TIMEOUT");
            SendStatusToClient();
        }
    }
    if (pending_command_ && now >= pending_deadline_)
    {
        if (pending_command_ == ROBOT_START)
        {
            uncertain_start_ = true;
        }
        if (pending_command_ == ROBOT_SET_TARGET)
        {
            target_confirmed_ = false;
        }
        pending_command_ = 0;
        UpdateGatewayState(State::SyncWait);
        SendLineToClient("[ERROR] ACK_TIMEOUT; querying actual state");
        RequestMcuStatus();
    }
    if (stop_requested_ && !terminal_latched_ && stop_deadline_ && now >= stop_deadline_)
    {
        UpdateGatewayState(State::SyncWait);
        stop_deadline_ = 0;
        uart_out_.RemoveUnsentHeartbeats();
        SendLineToClient("[ERROR] STOP_UNCONFIRMED; withdrawing heartbeat");
    }
    if (client_ >= 0 && options_.pc_timeout_ms != 0 && now - client_time_ >= options_.pc_timeout_ms)
    {
        HandleClientDisconnect();
    }
    if (have_status_ && !IsMcuStatusFresh(now) && !terminal_latched_)
    {
        if (state_ == State::Starting || state_ == State::Running)
        {
            RequestRobotStop(ROBOT_STOP_LINK_LOST);
        }
        uart_out_.RemoveUnsentHeartbeats();
        UpdateGatewayState(State::SyncWait);
        target_confirmed_ = false;
    }
    if (parser_.size && now - last_rx_byte_ > kFrameTimeoutMs)
    {
        robot_parser_init(&parser_);
    }
    if (uart_ >= 0 && now >= next_heartbeat_)
    {
        next_heartbeat_ = now + kHeartbeatIntervalMs;
        // 执行证据过期或停车无法确认时撤销保活，允许 MCU 自己的看门狗停车。
        const bool send_heartbeat = (!have_status_ && !stop_requested_) || IsMcuStatusFresh(now);
        if (send_heartbeat && !(stop_requested_ && !stop_deadline_))
        {
            RobotFrame f{};
            const uint16_t seq = AllocateRequestSequence();
            if (robot_pack_request(&f, ROBOT_HEARTBEAT, seq, 0) && QueueMcuFrame(f))
            {
                heartbeat_seq_ = seq;
            }
        }
        if (state_ == State::SyncWait || pending_command_ || stop_requested_)
        {
            RequestMcuStatus();
        }
    }
}

/**
 * @brief 初始化并运行 poll 调度循环，将就绪事件交给各连接处理
 * @return 进程退出码，零表示正常结束。
 */
int Gateway::Run()
{
    // 随机非零会话区分 Linux 网关重启前后的同号请求。
    const int random = open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if (random < 0)
    {
        return 1;
    }
    const ssize_t count = read(random, &session_, sizeof(session_));
    close(random);
    if (count != static_cast<ssize_t>(sizeof(session_)) || !session_)
    {
        return 1;
    }
    if (pipe2(signal_pipe_, O_NONBLOCK | O_CLOEXEC) < 0 || !InitializeListeners())
    {
        std::perror("robot_gateway startup");
        return 1;
    }
    signal_write_fd = signal_pipe_[1];
    struct sigaction action{};
    action.sa_handler = HandleTerminationSignal;
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
    SendLineToClient("[INFO] Gateway started; awaiting MCU synchronization");
    while (true)
    {
        ProcessPeriodicTimers(GetMonotonicTimeMs());
        if (quitting_ && (terminal_latched_ || (state_ == State::Idle && !pending_command_) ||
                          GetMonotonicTimeMs() >= quit_deadline_))
        {
            break;
        }
        // 固定数量的来源，每轮重建 fd 表。只有有待发数据才监听 POLLOUT。
        pollfd fds[] = {{listener_, static_cast<short>(quitting_ ? 0 : POLLIN), 0},
                        {client_, static_cast<short>(POLLIN | (tcp_out_.Empty() ? 0 : POLLOUT)), 0},
                        {uart_, static_cast<short>(POLLIN | (uart_out_.Empty() ? 0 : POLLOUT)), 0},
                        {uds_listener_, static_cast<short>(quitting_ ? 0 : POLLIN), 0},
                        {provisioner_, static_cast<short>(POLLIN | (uds_out_.empty() ? 0 : POLLOUT)), 0},
                        {signal_pipe_[0], POLLIN, 0}};
        const int n = poll(fds, 6, kPollTimeoutMs);
        if (n < 0)
        {
            if (errno == EINTR)
            {
                continue;
            }
            std::perror("poll");
            return 1;
        }
        // 退出信号只负责唤醒，实际停车与期限由周期处理统一推进。
        if (fds[5].revents & POLLIN)
        {
            uint8_t b[32];
            while (read(signal_pipe_[0], b, sizeof(b)) > 0)
            {
            }
        }
        // 接纳连接时维持单控制端，避免多个终端同时发车。
        if (fds[0].revents & POLLIN)
        {
            const int fd = accept4(listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (fd >= 0)
            {
                if (client_ >= 0)
                {
                    close(fd);
                }
                else
                {
                    client_ = fd;
                    client_time_ = GetMonotonicTimeMs();
                    SendLineToClient(options_.pc_timeout_ms == 0
                                         ? "[INFO] Connected; TCP inactivity timeout disabled"
                                         : "[INFO] Connected; TCP inactivity timeout=" +
                                               std::to_string(options_.pc_timeout_ms) +
                                               "ms; send periodic PING");
                    SendStatusToClient();
                }
            }
        }
        if (fds[3].revents & POLLIN)
        {
            const int fd = accept4(uds_listener_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (fd >= 0)
            {
                if (provisioner_ >= 0)
                {
                    close(fd);
                }
                else
                {
                    provisioner_ = fd;
                }
            }
        }
        // TCP 按换行组装命令，收发均限定本轮工作量。
        if (client_ >= 0 && fds[1].fd == client_)
        {
            if (fds[1].revents & POLLIN)
            {
                char bytes[1024];
                size_t budget = kIoByteBudget;
                while (client_ >= 0 && budget)
                {
                    const ssize_t k = recv(client_, bytes, sizeof(bytes), 0);
                    if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                    {
                        break;
                    }
                    if (k <= 0)
                    {
                        HandleClientDisconnect();
                        break;
                    }
                    budget -= static_cast<size_t>(k);
                    client_time_ = GetMonotonicTimeMs();
                    for (ssize_t j = 0; j < k && client_ >= 0; ++j)
                    {
                        const unsigned char ch = static_cast<unsigned char>(bytes[j]);
                        if (ch == '\n')
                        {
                            std::string line = tcp_input_;
                            tcp_input_.clear();
                            if (!line.empty() && line.back() == '\r')
                            {
                                line.pop_back();
                            }
                            HandleClientCommand(line);
                        }
                        else if (ch == 0 || ch > 126 || (ch < 32 && ch != '\r' && ch != '\t') ||
                                 tcp_input_.size() >= kClientLineLimit)
                        {
                            HandleClientDisconnect();
                            break;
                        }
                        else
                        {
                            tcp_input_ += static_cast<char>(ch);
                        }
                    }
                }
            }
            if (client_ >= 0 && (fds[1].revents & POLLOUT) && !tcp_out_.Flush(client_, true))
            {
                HandleClientDisconnect();
            }
            if (client_ >= 0 && (fds[1].revents & (POLLHUP | POLLERR | POLLNVAL)))
            {
                HandleClientDisconnect();
            }
        }
        // UART 是字节流，完整帧通过会话与序号校验后才能影响任务。
        if (uart_ >= 0 && fds[2].fd == uart_)
        {
            if (fds[2].revents & POLLIN)
            {
                uint8_t bytes[kReceiveBufferSize];
                size_t budget = kIoByteBudget;
                while (uart_ >= 0 && budget)
                {
                    const ssize_t k = read(uart_, bytes, sizeof(bytes));
                    if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                    {
                        break;
                    }
                    if (k <= 0)
                    {
                        HandleSerialDisconnect();
                        break;
                    }
                    budget -= static_cast<size_t>(k);
                    last_rx_byte_ = GetMonotonicTimeMs();
                    for (ssize_t j = 0; j < k; ++j)
                    {
                        RobotFrame f{};
                        if (robot_parser_feed(&parser_, bytes[j], &f))
                        {
                            HandleMcuFrame(f);
                        }
                    }
                }
            }
            if (uart_ >= 0 && (fds[2].revents & POLLOUT) && !uart_out_.Flush(uart_, false))
            {
                HandleSerialDisconnect();
            }
            if (uart_ >= 0 && (fds[2].revents & (POLLHUP | POLLERR | POLLNVAL)))
            {
                HandleSerialDisconnect();
            }
        }
        // UDS 每条消息保持边界，切网锁只由匹配轮次的消息更新。
        if (provisioner_ >= 0 && fds[4].fd == provisioner_)
        {
            if (fds[4].revents & POLLIN)
            {
                for (int i = 0; i < 8 && provisioner_ >= 0; ++i)
                {
                    char bytes[kReceiveBufferSize];
                    const ssize_t k = recv(provisioner_, bytes, sizeof(bytes), MSG_TRUNC);
                    if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                    {
                        break;
                    }
                    if (k <= 0 || k >= static_cast<ssize_t>(sizeof(bytes)))
                    {
                        HandleProvisionerDisconnect();
                        break;
                    }
                    HandleProvisionerMessage(std::string(bytes, static_cast<size_t>(k)));
                }
            }
            if (provisioner_ >= 0 && (fds[4].revents & POLLOUT))
            {
                for (int i = 0; i < 8 && !uds_out_.empty(); ++i)
                {
                    const auto &s = uds_out_.front();
                    const ssize_t k = send(provisioner_, s.data(), s.size(), MSG_NOSIGNAL);
                    if (k < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                    {
                        break;
                    }
                    if (k != static_cast<ssize_t>(s.size()))
                    {
                        HandleProvisionerDisconnect();
                        break;
                    }
                    uds_out_.pop_front();
                }
            }
            if (provisioner_ >= 0 && (fds[4].revents & (POLLHUP | POLLERR | POLLNVAL)))
            {
                HandleProvisionerDisconnect();
            }
        }
    }
    SendLineToClient("[INFO] Gateway exiting; unconfirmed motion remains MCU watchdog responsibility");
    return 0;
}
} // namespace robot
