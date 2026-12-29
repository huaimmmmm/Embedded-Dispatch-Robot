#pragma once

#include "wifi_provisioning.h"
#include <gio/gio.h>
#include <atomic>
#include <string>

namespace voice
{

/**
 * @brief       每次 Start 创建独立的系统总线连接。仅由配网线程在私有 GLib 上下文中驱动。
 * @function    BleWifiService()
 * @author      huaimin
 */
class BleWifiService
{
  public:
    /**
     * @brief       借用同一工作线程持有的配网会话；析构前会话必须保持有效。
     * @function    BleWifiService()
     * @author      huaimin
     * @param       session  本轮配网会话，只由当前工作线程访问。
     */
    explicit BleWifiService(WifiProvisioning &session) : session_(session) {}

    BleWifiService(const BleWifiService &) = delete;
    BleWifiService &operator=(const BleWifiService &) = delete;
    /**
     * @brief       注销已注册的对象并释放连接；部分初始化失败时也可调用。
     * @function    ~BleWifiService()
     * @author      huaimin
     */
    ~BleWifiService();
    /**
     * @brief       上电并完成 GATT 和广播注册，启动中也允许请求停止。
     * @function    Open()
     * @author      huaimin
     * @param       stop    外部停止标志，注册期间持续检查。
     * @return      全部注册成功且服务仍有效时为 true。
     */
    bool Open(const std::atomic<bool> &stop);
    /**
     * @brief       处理已到达的蓝牙事件。
     * @function    Pump()
     * @author      huaimin
     * @return      连接和服务仍可用时为 true，否则为 false。
     */
    bool Pump();
    /**
     * @brief       撤销注册并关闭专用连接，失败也释放本地引用。
     * @function    Close()
     * @author      huaimin
     * @return      远端注销与本地关闭均成功时为 true。
     */
    bool Close();
    /**
     * @brief       仅接受来自本次注册的 BlueZ 进程的写入。
     * @function    Write()
     * @author      huaimin
     * @param       sender      D-Bus 消息来源。
     * @param       parameters  手机写入的值和选项，由 D-Bus 持有。
     * @param       invocation  本次调用的应答句柄，由 D-Bus 持有。
     */
    void Write(const char *sender, GVariant *parameters, GDBusMethodInvocation *invocation);
    // 状态特征只在所属 GLib 线程内读写。完整快照走 ReadValue，Notify 每条不超过 20 字节。
    /**
     * @brief 处理状态特征分段读取及通知订阅的 D-Bus 请求
     * @param sender D-Bus 方法发送方唯一名称
     * @param method D-Bus 方法名
     * @param parameters D-Bus 输入参数变体
     * @param invocation 用于返回结果或错误的 D-Bus 调用对象
     * @return 无返回值。
     */
    void StatusMethod(const char *sender, const char *method, GVariant *parameters,
                      GDBusMethodInvocation *invocation);
    /**
     * @brief 刷新完整网络快照，并按变化或配网轮次推送短通知
     * @param ipv4 实际 IPv4 地址，未知时为空
     * @param ssid_hex 实际 SSID 的十六进制表示
     * @param gateway_error 网关同步错误文本，正常时为空
     * @return 无返回值。
     */
    void UpdateStatus(const std::string &ipv4, const std::string &ssid_hex, const std::string &gateway_error);
    /**
     * @brief 构造状态特征的 UUID、属性值及订阅状态
     * @param name D-Bus 属性名
     * @return 只读名称或当前属性值。
     */
    GVariant *StatusProperty(const char *name) const;
    /**
     * @brief 更新状态特征并向已订阅手机发送不超过 ATT 默认容量的通知
     * @param text 待发送文本内容
     * @return 无返回值。
     */
    void Notify(const std::string &text);

    /**
     * @brief       手机断开或被移除时通知收集中的会话。
     * @function    Disconnect()
     * @author      huaimin
     * @param       device  BlueZ 设备路径。
     */
    void Disconnect(const char *device)
    {
        session_.Disconnected(device);
    }

    /**
     * @brief       标记外部释放或蓝牙服务重启。
     * @function    LostService()
     * @author      huaimin
     */
    void LostService()
    {
        lost_ = true;
    }

  private:
    /**
     * @brief       向 BlueZ 注册 GATT 应用或广播，并等待异步结果。
     * @function    Register()
     * @author      huaimin
     * @param       interface  管理器的 D-Bus 接口名。
     * @param       method     注册方法名。
     * @param       path       待注册对象路径。
     * @param       stop       注册期间的停止标志。
     * @return      BlueZ 确认注册时为 true。
     */
    bool Register(const char *interface, const char *method, const char *path, const std::atomic<bool> &stop);
    WifiProvisioning &session_;
    GDBusConnection *bus_ = nullptr;
    GDBusNodeInfo *node_ = nullptr;
    std::string owner_;
    guint objects_[5]{};
    bool notifying_ = false;
    std::string status_ = "state=STARTING;ip=-;ssid_hex=-;result=-1;recovery=0";
    std::string notice_;
    std::string last_ip_;
    std::string last_error_;
    int last_state_ = -1;
    uint32_t last_result_revision_ = 0;
    guint subscriptions_[3]{};
    bool registered_ = false;
    bool advertising_ = false;
    bool lost_ = false;
};
} // namespace voice
