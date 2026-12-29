#pragma once

#include "wifi_provisioning.h"
#include <sys/types.h>
#include <cstdint>

namespace voice
{

/**
 * @brief       板端独占的配置文件和 S30wifi 重启进程，只在配网线程访问。
 * @author      huaimin
 */
class BoardWifiBackend final : public WifiBackend
{
  public:
    /**
     * @brief 向网关异步申请切网许可，授权前不得修改真实配置。
     * @param round 本进程内配网轮次
     * @param now_ms 当前单调时钟毫秒值
     * @return 无返回值。
     */
    void BeginPermission(uint32_t round, int64_t now_ms) override
    {
        gateway_.RequestSwitchPermit(round, now_ms);
    }

    /**
     * @brief 读取网关许可，交给配网状态机决定是否继续保存配置。
     * @return 本轮许可的等待、允许或拒绝状态。
     */
    GatewayClient::Permit Permission() const override
    {
        return gateway_.GetSwitchPermit();
    }

    /**
     * @brief 检查许可所依赖的 UDS 连接是否仍有效。
     * @return 连接仍有效时返回 true。
     */
    bool PermissionAlive() const override
    {
        return gateway_.IsConnected();
    }

    /**
     * @brief 将本轮结果报告给网关，等待其登记确认。
     * @param result 本轮配网结果
     * @param recovery 本轮失败恢复结果
     * @return 无返回值。
     */
    void FinishPermission(WifiProvisioningResult result, WifiRecoveryResult recovery) override
    {
        gateway_.ReportSwitchOutcome(std::to_string(result) + " " + std::to_string(recovery));
    }

    /**
     * @brief 返回由当前配网线程独占访问的网关客户端
     * @return 网关客户端引用，其生命周期与本后端一致。
     */
    GatewayClient &GetGatewayClient()
    {
        return gateway_;
    }

    /**
     * @brief 保存新配置，具体备份及回退语义与 WifiBackend::Save 一致。
     * @param mode 预览或真实应用模式
     * @param ssid 目标网络名称
     * @param password 暂存密码，仅用于配置写入
     * @return 成功保存返回 true，失败返回 false。
     */
    bool Save(WifiProvisioningMode mode, const std::string &ssid, const char *password) override;
    /**
     * @brief       启动一次 S30wifi 重启。参见 WifiBackend::BeginRestart。
     * @function    BeginRestart()
     * @author      huaimin
     */
    bool BeginRestart() override;
    /**
     * @brief       非阻塞查询重启结果，完成后回收子进程。参见 WifiBackend::PollRestart。
     * @function    PollRestart()
     * @author      huaimin
     */
    Restart PollRestart() override;
    /**
     * @brief       验证目标或旧热点的关联与 IPv4。参见 WifiBackend::Connected。
     * @function    Connected()
     * @author      huaimin
     */
    bool Connected(bool previous) override;
    /**
     * @brief       恢复本轮写入前的配置。参见 WifiBackend::Restore。
     * @function    Restore()
     * @author      huaimin
     */
    bool Restore() override;

    /**
     * @brief       报告本轮写入前是否保存过旧配置。
     * @function    HadPrevious()
     * @author      huaimin
     */
    bool HadPrevious() const override
    {
        return had_previous_;
    }

    /**
     * @brief       新配置验证成功后移除本轮备份。参见 WifiBackend::Commit。
     * @function    Commit()
     * @author      huaimin
     */
    bool Commit() override;

  private:
    GatewayClient gateway_;
    bool had_previous_ = false;
    std::string target_ssid_;
    std::string previous_ssid_;
    pid_t restart_pid_ = -1;
    int64_t restart_deadline_ = 0;
};

} // namespace voice
