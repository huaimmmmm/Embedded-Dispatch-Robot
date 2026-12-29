#pragma once

#include "wifi_provisioning_task.h"
#include "gateway_client.h"

#include <cstddef>
#include <cstdint>
#include <string>

namespace voice
{

/** @brief 把板端文件和网络操作隔离出来，Ubuntu 测试用模拟实现。 */
class WifiBackend
{
  public:
    enum class Restart
    {
        Pending,
        Success,
        Failed
    };
    /**
     * @brief       经基类指针销毁板端或模拟后端时释放其资源。
     * @function    ~WifiBackend()
     * @author      huaimin
     */
    virtual ~WifiBackend() = default;
    // 每轮写真实配置前先异步申请网关许可。此处绝不等待回复。
    virtual void BeginPermission(uint32_t round, int64_t now_ms) = 0;
    virtual GatewayClient::Permit Permission() const = 0;
    virtual void FinishPermission(WifiProvisioningResult result, WifiRecoveryResult recovery) = 0;
    virtual bool PermissionAlive() const = 0;
    /**
     * @brief       同步写入新配置。失败时尽可能保持原配置，返回前不再引用密码。
     * @function    Save()
     * @author      huaimin
     * @param       mode      预览、仅保存或自动切网模式。
     * @param       ssid      目标热点名。
     * @param       password  目标热点密码，仅在调用期间借用。
     * @return      配置已按本轮模式处理成功时为 true。
     */
    virtual bool Save(WifiProvisioningMode mode, const std::string &ssid, const char *password) = 0;
    /**
     * @brief       启动一次异步 S30wifi restart；成功创建子进程时返回 true。
     * @function    BeginRestart()
     * @author      huaimin
     */
    virtual bool BeginRestart() = 0;
    /**
     * @brief       非阻塞查询重启命令，结束时负责回收子进程；返回当前执行结果。
     * @function    PollRestart()
     * @author      huaimin
     */
    virtual Restart PollRestart() = 0;
    /**
     * @brief       验证目标网络或原网络的连接和 IPv4。
     * @function    Connected()
     * @author      huaimin
     * @param       previous  为 true 时检查回退前的原网络。
     * @return      目标网络满足连接条件时为 true。
     */
    virtual bool Connected(bool previous) = 0;
    /**
     * @brief       还原旧配置，首次配网时移除本轮配置；操作成功时返回 true。
     * @function    Restore()
     * @author      huaimin
     */
    virtual bool Restore() = 0;
    /**
     * @brief       查询本轮开始前是否存在旧配置；存在时返回 true。
     * @function    HadPrevious()
     * @author      huaimin
     */
    virtual bool HadPrevious() const = 0;
    /**
     * @brief       新网络已验证，清理本轮备份；成功时返回 true。
     * @function    Commit()
     * @author      huaimin
     */
    virtual bool Commit() = 0;
};

enum class WifiWrite
{
    Accepted,
    Invalid,
    Busy,
    SaveFailed
};

/** @brief 一轮只允许一台手机提供凭据。所有方法在同一配网线程中执行，时间单位为毫秒。 */
class WifiProvisioning
{
  public:
    /**
     * @brief       建立一轮配网状态机，不持有后端和回调上下文的所有权。
     * @function    WifiProvisioning()
     * @author      huaimin
     * @param       backend    板端或模拟网络操作，在本实例析构前保持有效。
     * @param       mode       本轮配网模式。
     * @param       callback   每轮完成通知，可为空。
     * @param       user_data  透传给回调，由调用者持有。
     * @param       on_switch  即将切网时的通知，可为空。
     */
    WifiProvisioning(WifiBackend &backend, WifiProvisioningMode mode, WifiProvisioningCallback callback,
                     void *user_data, WifiSwitchCallback on_switch = nullptr);
    /**
     * @brief       清除本轮保存的凭据；不销毁调用者持有的后端。
     * @function    ~WifiProvisioning()
     * @author      huaimin
     */
    ~WifiProvisioning();
    WifiProvisioning(const WifiProvisioning &) = delete;
    WifiProvisioning &operator=(const WifiProvisioning &) = delete;

    /**
     * @brief       接收一条原协议写入，两项凭据齐全后立即提交。
     * @function    Receive()
     * @author      huaimin
     * @param       device  发送凭据的 BlueZ 设备路径。
     * @param       bytes   本次写入的原始字节，仅在调用期间借用。
     * @param       write_size_bytes  写入字节数。
     * @param       now_ms            单调时钟的毫秒值，用于输入超时。
     * @return      写入结果；无效写入不会建立新会话。
     */
    WifiWrite Receive(const std::string &device, const uint8_t *bytes, size_t write_size_bytes,
                      int64_t now_ms);
    /**
     * @brief       手机断开时只丢弃该手机尚未提交的半份凭据。
     * @function    Disconnected()
     * @author      huaimin
     * @param       device  断开的 BlueZ 设备路径。
     */
    void Disconnected(const std::string &device);
    /**
     * @brief       推进连接、超时和恢复流程；提交前再检查取消请求。
     * @function    Tick()
     * @author      huaimin
     * @param       now_ms            当前单调时钟毫秒值。
     * @param       cancel_requested  可选的本轮取消检查函数。
     */
    void Tick(int64_t now_ms, bool (*cancel_requested)(uint32_t) = nullptr);
    /**
     * @brief       已启动的重启命令需要先回收，再回退，避免两次重启并发。
     * @function    Cancel()
     * @author      huaimin
     */
    void Cancel();

    /**
     * @brief       返回当前轮次的配网状态。
     * @function    State()
     * @author      huaimin
     */
    WifiProvisioningState State() const
    {
        return state_;
    }

    /**
     * @brief       返回本轮序号，用于隔离迟到的取消请求。
     * @function    Round()
     * @author      huaimin
     */
    uint32_t ResultRevision() const
    {
        return result_revision_;
    }

    int LastResult() const
    {
        return last_result_;
    }

    int LastRecovery() const
    {
        return last_recovery_;
    }

    uint32_t Round() const
    {
        return round_;
    }

  private:
    /**
     * @brief       覆盖并清除仍保存在本实例中的 SSID 和密码。
     * @function    ClearCredentials()
     * @author      huaimin
     */
    void ClearCredentials();
    bool SaveCredentials(int64_t now_ms);
    uint32_t result_revision_ = 0;
    int last_result_ = -1;
    int last_recovery_ = 0;
    /**
     * @brief       结束当前轮次并通知调用者。
     * @function    Finish()
     * @author      huaimin
     * @param       result    本轮操作结果。
     * @param       recovery  回退后的网络恢复结果。
     */
    void Finish(WifiProvisioningResult result, WifiRecoveryResult recovery = WIFI_NO_ROLLBACK);
    /**
     * @brief       撤销本轮配置并恢复原网络。
     * @function    Rollback()
     * @author      huaimin
     * @param       reason  触发回退的失败原因。
     */
    void Rollback(WifiProvisioningResult reason);

    WifiBackend &backend_;
    WifiProvisioningMode mode_;
    WifiProvisioningCallback callback_;
    void *user_data_;
    WifiSwitchCallback on_switch_;
    WifiProvisioningState state_ = WIFI_WAITING;
    WifiProvisioningResult failure_ = WIFI_CANCELLED;
    std::string device_;
    std::string ssid_;
    char password_[64]{};
    uint32_t round_ = 0;
    int64_t next_action_ms_ = 0;
    int64_t deadline_ms_ = 0;
    bool restarting_ = false;
    bool cancelling_ = false;
};

} // namespace voice
