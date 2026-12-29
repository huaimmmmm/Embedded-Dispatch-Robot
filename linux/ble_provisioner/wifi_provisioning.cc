#include "wifi_provisioning.h"

#include <cstdint>
#include <cstring>

namespace voice
{
namespace
{
// 配网状态机超时与协议字段长度限制常量（按用途分组）。
constexpr int64_t kInputTimeoutMs = 60000;
constexpr int64_t kRestartDelayMs = 2000;
constexpr int64_t kCheckIntervalMs = 2000;
constexpr int64_t kConnectionTimeoutMs = 40000;

constexpr size_t kFieldPrefixLen = 5; // "SSID=" 或 "PASS=" 长度
constexpr size_t kMaxWriteBytes = 128;
constexpr size_t kMaxSsidBytes = 32;
constexpr size_t kMinPassBytes = 8;
constexpr size_t kMaxPassBytes = 63;
constexpr uint8_t kAsciiPrintableMin = 0x20;
constexpr uint8_t kAsciiPrintableMax = 0x7e;
} // namespace

/**
 * @brief       构造 Wi-Fi 配网状态机实例
 * @function    WifiProvisioning()
 *
 *              保存后端依赖与结果回调，单个实例生命周期覆盖同一配网任务内的多轮配网。
 *
 * @author      huaimin
 * @param       backend    底层配置读写与切网验证后端引用
 * @param       mode       配网模式（预览 / 仅创建 / 自动切网）
 * @param       callback   单轮配网结果回调（可为 nullptr）
 * @param       user_data  透传给回调的用户上下文指针
 * @param       on_switch  开始切网前的同步通知回调（可为 nullptr）
 */
WifiProvisioning::WifiProvisioning(WifiBackend &backend, WifiProvisioningMode mode,
                                   WifiProvisioningCallback callback, void *user_data,
                                   WifiSwitchCallback on_switch)
    : backend_(backend), mode_(mode), callback_(callback), user_data_(user_data), on_switch_(on_switch)
{
}

/**
 * @brief       析构配网状态机并立即擦除残留明文凭据
 * @function    ~WifiProvisioning()
 * @author      huaimin
 */
WifiProvisioning::~WifiProvisioning()
{
    ClearCredentials();
}

/**
 * @brief       安全擦除密码缓冲并清空本轮设备与 SSID 记录
 * @function    ClearCredentials()
 *
 *              通过 volatile 指针逐字节清零密码数组，防止编译器优化掉擦除操作。
 *
 * @author      huaimin
 */
void WifiProvisioning::ClearCredentials()
{
    volatile char *secret = password_;
    for (size_t i = 0; i < sizeof(password_); ++i)
    {
        secret[i] = 0;
    }

    device_.clear();
    ssid_.clear();
}

/**
 * @brief       统一收口单轮配网流程，复位状态并触发唯一结果回调
 * @function    Finish()
 *
 *              所有成功、失败、超时、取消与回滚路径均在此汇合，确保每轮最多上报一次结果。
 *
 * @author      huaimin
 * @param       result    本轮配网最终结果码
 * @param       recovery  失败回滚恢复状态码
 */
void WifiProvisioning::Finish(WifiProvisioningResult result, WifiRecoveryResult recovery)
{
    ++result_revision_;
    last_result_ = result;
    last_recovery_ = recovery;
    backend_.FinishPermission(result, recovery);
    // 清理明文凭据并复位状态机内部标志与计时器。
    ClearCredentials();
    state_ = WIFI_WAITING;
    restarting_ = false;
    cancelling_ = false;
    deadline_ms_ = 0;
    next_action_ms_ = 0;

    // 上报本轮最终结果。
    if (callback_ != nullptr)
    {
        callback_(result, recovery, user_data_);
    }
}

/**
 * @brief       接收并校验手机写入的 SSID= 或 PASS= 字段
 * @function    Receive()
 *
 *              允许先写密码再写 SSID；无效写入不会抢占或新建会话。
 *              当两个字段收齐后先等待网关许可，许可通过才落盘；WIFI_AUTO 随后触发 on_switch_
 *              通知主程序暂停使用旧网络，延迟 2 秒后执行重启以保证 BLE 写应答先送达手机。
 *
 * @author      huaimin
 * @param       device  发起写入的蓝牙设备对象路径
 * @param       bytes   写入数据首地址
 * @param       write_size_bytes  写入字节数
 * @param       now_ms            当前单调时钟（毫秒）
 * @return      WifiWrite::Accepted   写入已接受（可能已触发落盘/切网）
 *              WifiWrite::Busy       已有其他设备或切网流程正在进行
 *              WifiWrite::Invalid    字段前缀、长度或字符集不合法
 *              WifiWrite::SaveFailed 配置文件落盘失败
 */
WifiWrite WifiProvisioning::Receive(const std::string &device, const uint8_t *bytes, size_t write_size_bytes,
                                    int64_t now_ms)
{
    // 1. 先检查上一轮采集是否已超时，超时则立即释放会话给新请求。
    if ((state_ == WIFI_COLLECTING) && (now_ms >= deadline_ms_))
    {
        Finish(WIFI_INPUT_TIMEOUT);
    }

    // 2. 非空闲且非同一设备的采集阶段一律返回忙。
    if ((state_ != WIFI_WAITING) && ((state_ != WIFI_COLLECTING) || (device_ != device)))
    {
        return WifiWrite::Busy;
    }

    // 3. 校验设备标识、指针与整体报文长度范围。
    if (device.empty() || (bytes == nullptr) || (write_size_bytes <= kFieldPrefixLen) ||
        (write_size_bytes > kMaxWriteBytes))
    {
        return WifiWrite::Invalid;
    }

    // 4. 按前缀分别校验 SSID（1..32 字节且无 NUL）与 PASS（8..63 可打印 ASCII）。
    const bool is_ssid = (std::memcmp(bytes, "SSID=", kFieldPrefixLen) == 0);
    const uint8_t *value = bytes + kFieldPrefixLen;
    const size_t field_length_bytes = write_size_bytes - kFieldPrefixLen;

    if (is_ssid)
    {
        if ((field_length_bytes > kMaxSsidBytes) || (std::memchr(value, 0, field_length_bytes) != nullptr))
        {
            return WifiWrite::Invalid;
        }
    }
    else
    {
        if ((std::memcmp(bytes, "PASS=", kFieldPrefixLen) != 0) || (field_length_bytes < kMinPassBytes) ||
            (field_length_bytes > kMaxPassBytes))
        {
            return WifiWrite::Invalid;
        }
        for (size_t i = 0; i < field_length_bytes; ++i)
        {
            if ((value[i] < kAsciiPrintableMin) || (value[i] > kAsciiPrintableMax))
            {
                return WifiWrite::Invalid;
            }
        }
    }

    // 5. 首次收到合法字段时建立新会话并启动采集倒计时，防止重复写入无限占坑。
    if (state_ == WIFI_WAITING)
    {
        if (++round_ == 0)
        {
            ++round_;
        }
        device_ = device;
        state_ = WIFI_COLLECTING;
        deadline_ms_ = now_ms + kInputTimeoutMs;
    }

    // 6. 暂存当前字段；若另一字段尚未到达则直接应答等待。
    if (is_ssid)
    {
        ssid_.assign(reinterpret_cast<const char *>(value), field_length_bytes);
    }
    else
    {
        std::memcpy(password_, value, field_length_bytes);
        password_[field_length_bytes] = '\0';
    }
    if (ssid_.empty() || (password_[0] == '\0'))
    {
        return WifiWrite::Accepted;
    }

    // 收齐两项凭据后，真实配置必须先获网关授权。BLE 写应答立即返回。
    if (mode_ != WIFI_PREVIEW)
    {
        state_ = WIFI_AUTHORIZING;
        backend_.BeginPermission(round_, now_ms);
        return WifiWrite::Accepted;
    }
    return SaveCredentials(now_ms) ? WifiWrite::Accepted : WifiWrite::SaveFailed;
}

/**
 * @brief 在取得许可后保存配置，保存失败则完成本轮失败处理。
 * @param now_ms 当前单调时钟毫秒值
 * @return 保存成功返回 true，失败返回 false。
 */
bool WifiProvisioning::SaveCredentials(int64_t now_ms)
{
    // 7. 凭据收齐后立即落盘并立刻擦除内存中的明文密码。
    const bool saved = backend_.Save(mode_, ssid_, password_);
    ClearCredentials();
    if (!saved)
    {
        Finish(WIFI_SAVE_FAILED);
        return false;
    }

    // 8. 自动切网模式下先同步通知主应用停用旧网，再延迟重启 Wi-Fi；其余模式直接结束。
    if (mode_ == WIFI_AUTO)
    {
        if (on_switch_ != nullptr)
        {
            on_switch_(user_data_);
        }
        state_ = WIFI_CONNECTING;
        next_action_ms_ = now_ms + kRestartDelayMs;
    }
    else
    {
        Finish(WIFI_CONFIG_SAVED);
    }

    return true;
}

/**
 * @brief       处理蓝牙设备断连事件
 * @function    Disconnected()
 *
 *              仅在凭据尚未收齐的采集阶段取消会话；一旦配置已落盘进入切网验证，
 *              允许手机断连离开，板端继续完成联网验证。
 *
 * @author      huaimin
 * @param       device  断开连接的蓝牙设备对象路径
 */
void WifiProvisioning::Disconnected(const std::string &device)
{
    if ((state_ == WIFI_COLLECTING) && (device == device_))
    {
        Finish(WIFI_CANCELLED);
    }
}

/**
 * @brief       请求取消当前正在进行的配网流程
 * @function    Cancel()
 *
 *              采集阶段立即结束；尚未启动 S30wifi 的延迟窗口内直接撤回文件不打断旧网；
 *              已进入重启或验证阶段则置 cancelling_ 标志等待安全回滚。
 *              已处于回滚阶段时忽略重复取消，避免中断网络恢复。
 *
 * @author      huaimin
 */
void WifiProvisioning::Cancel()
{
    if (state_ == WIFI_COLLECTING || state_ == WIFI_AUTHORIZING)
    {
        Finish(WIFI_CANCELLED);
    }
    else if ((state_ == WIFI_CONNECTING) && !restarting_)
    {
        // 仍在等待 BLE 写入应答送达，尚未重启网卡，直接撤回配置文件即可。
        const bool previous = backend_.HadPrevious();
        const bool restored = backend_.Restore();
        Finish(WIFI_CANCELLED,
               !restored ? WIFI_RESTORE_FAILED : (previous ? WIFI_CONFIG_RESTORED : WIFI_CONFIG_REMOVED));
    }
    else if ((state_ == WIFI_CONNECTING) || (state_ == WIFI_VERIFYING))
    {
        cancelling_ = true;
    }
}

/**
 * @brief       启动失败回滚流程：恢复旧配置文件并串行重启 Wi-Fi
 * @function    Rollback()
 *
 *              先撤销配置文件变更再重启网络；任一步失败立即结束并上报 WIFI_RESTORE_FAILED。
 *
 * @author      huaimin
 * @param       reason  触发本次回滚的原始失败原因
 */
void WifiProvisioning::Rollback(WifiProvisioningResult reason)
{
    failure_ = reason;
    state_ = WIFI_RESTORING;

    if (!backend_.Restore() || !backend_.BeginRestart())
    {
        Finish(reason, WIFI_RESTORE_FAILED);
        return;
    }

    restarting_ = true;
}

/**
 * @brief       状态机统一周期驱动入口（超时、重启轮询与联网验证）
 * @function    Tick()
 *
 *              由工作线程事件循环定时调用，单计时源驱动所有阶段转换，不遗留跨轮计时器。
 *
 * @author      huaimin
 * @param       now_ms            当前单调时钟（毫秒）
 * @param       cancel_requested  可选测试/外部取消检测钩子，入参为当前配网轮次号
 */
void WifiProvisioning::Tick(int64_t now_ms, bool (*cancel_requested)(uint32_t))
{
    // 1. 空闲态无需推进；采集态仅检查输入超时。
    if (state_ == WIFI_WAITING)
    {
        return;
    }
    if (state_ == WIFI_COLLECTING)
    {
        if (now_ms >= deadline_ms_)
        {
            Finish(WIFI_INPUT_TIMEOUT);
        }
        return;
    }

    if (state_ == WIFI_AUTHORIZING)
    {
        if (cancel_requested && cancel_requested(round_))
        {
            Finish(WIFI_CANCELLED);
        }
        else if (backend_.Permission() == GatewayClient::Permit::Allowed)
        {
            SaveCredentials(now_ms);
        }
        else if (backend_.Permission() == GatewayClient::Permit::Denied)
        {
            Finish(WIFI_GATEWAY_DENIED);
        }
        return;
    }
    // 授权连接在动作期间丢失时，停止继续切网并沿用原有回退流程。
    if ((state_ == WIFI_CONNECTING || state_ == WIFI_VERIFYING) && !backend_.PermissionAlive())
    {
        Cancel();
    }

    // 2. 若 S30wifi 子进程正在运行，优先轮询其结束状态。
    const bool restoring = (state_ == WIFI_RESTORING);
    if (restarting_)
    {
        const WifiBackend::Restart result = backend_.PollRestart();
        if (result == WifiBackend::Restart::Pending)
        {
            return;
        }

        restarting_ = false;
        if (restoring)
        {
            if (result == WifiBackend::Restart::Failed)
            {
                Finish(failure_, WIFI_RESTORE_FAILED);
                return;
            }
            if (!backend_.HadPrevious())
            {
                Finish(failure_, WIFI_CONFIG_REMOVED);
                return;
            }
        }
        else
        {
            if (cancelling_ || (result == WifiBackend::Restart::Failed))
            {
                Rollback(cancelling_ ? WIFI_CANCELLED : WIFI_RESTART_FAILED);
                return;
            }
            state_ = WIFI_VERIFYING;
        }

        // 重启成功后进入联网验证窗口，设置下次检查点与总超时。
        next_action_ms_ = now_ms + kCheckIntervalMs;
        deadline_ms_ = now_ms + kConnectionTimeoutMs;
        return;
    }

    // 3. 非回滚状态下检测到取消标志，立即转入回滚。
    if (!restoring && cancelling_)
    {
        Rollback(WIFI_CANCELLED);
        return;
    }

    // 4. 未到下次动作时间则继续等待。
    if (now_ms < next_action_ms_)
    {
        return;
    }

    // 5. 延迟窗口到期后正式拉起 S30wifi 重启新配置。
    if (state_ == WIFI_CONNECTING)
    {
        restarting_ = backend_.BeginRestart();
        if (!restarting_)
        {
            Rollback(WIFI_RESTART_FAILED);
        }
        return;
    }

    // 6. 新旧网络各自在独立期限内验证连通性，失败不删除旧配置备份。
    const bool connected = backend_.Connected(restoring);
    if (!restoring && (cancel_requested != nullptr) && cancel_requested(round_))
    {
        Rollback(WIFI_CANCELLED);
    }
    else if (connected)
    {
        if (restoring)
        {
            Finish(failure_, WIFI_RECONNECTED);
        }
        else
        {
            Finish(backend_.Commit() ? WIFI_CONNECTED : WIFI_BACKUP_RETAINED);
        }
    }
    else if (now_ms >= deadline_ms_)
    {
        if (restoring)
        {
            Finish(failure_, WIFI_RESTORE_FAILED);
        }
        else
        {
            Rollback(WIFI_CONNECTION_TIMEOUT);
        }
    }
    else
    {
        next_action_ms_ = now_ms + kCheckIntervalMs;
    }
}
} // namespace voice
