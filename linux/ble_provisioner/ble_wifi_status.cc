#include "ble_wifi_service.h"
#include "ble_wifi_constants.h"
#include "logger.h"
#include <cstring>

namespace voice
{
namespace
{
/**
 * @brief 将文本封装为 D-Bus 字节数组变体，交由 GLib 变体所有权规则管理
 * @param text 待发送文本内容
 * @return 只读名称或当前属性值。
 */
GVariant *Bytes(const std::string &text)
{
    return g_variant_new_fixed_array(G_VARIANT_TYPE_BYTE, text.data(), text.size(), 1);
}
} // namespace

/**
 * @brief 构造状态特征的 UUID、属性值及订阅状态
 * @param name D-Bus 属性名
 * @return 只读名称或当前属性值。
 */
GVariant *BleWifiService::StatusProperty(const char *name) const
{
    if (std::strcmp(name, "UUID") == 0)
    {
        return g_variant_new_string(STATUS_UUID);
    }
    if (std::strcmp(name, "Service") == 0)
    {
        return g_variant_new_object_path(SERVICE_PATH);
    }
    if (std::strcmp(name, "Flags") == 0)
    {
        const gchar *flags[] = {"read", "notify", nullptr};
        return g_variant_new_strv(flags, -1);
    }
    if (std::strcmp(name, "Value") == 0)
    {
        return Bytes(notice_);
    }
    if (std::strcmp(name, "Notifying") == 0)
    {
        return g_variant_new_boolean(notifying_);
    }
    return nullptr;
}

/**
 * @brief 更新状态特征并向已订阅手机发送不超过 ATT 默认容量的通知
 * @param text 待发送文本内容
 * @return 无返回值。
 */
void BleWifiService::Notify(const std::string &text)
{
    // 默认 ATT MTU=23 时可用 20 字节，IP 和数字状态事件分别发送，避免截断。
    if (text.size() > 20)
    {
        return;
    }
    notice_ = text;
    if (!notifying_ || !bus_ || lost_)
    {
        return;
    }
    GVariantBuilder changed;
    g_variant_builder_init(&changed, G_VARIANT_TYPE("a{sv}"));
    g_variant_builder_add(&changed, "{sv}", "Value", Bytes(text));
    g_dbus_connection_emit_signal(bus_, nullptr, STATUS_PATH, "org.freedesktop.DBus.Properties",
                                  "PropertiesChanged",
                                  g_variant_new("(sa{sv}as)", CHAR_IFACE, &changed, nullptr), nullptr);
}

/**
 * @brief 处理状态特征分段读取及通知订阅的 D-Bus 请求
 * @param sender D-Bus 方法发送方唯一名称
 * @param method D-Bus 方法名
 * @param parameters D-Bus 输入参数变体
 * @param invocation 用于返回结果或错误的 D-Bus 调用对象
 * @return 无返回值。
 */
void BleWifiService::StatusMethod(const char *sender, const char *method, GVariant *parameters,
                                  GDBusMethodInvocation *invocation)
{
    if (!advertising_ || lost_ || !sender || owner_ != sender)
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.NotPermitted",
                                                   "Service unavailable");
        return;
    }
    if (std::strcmp(method, "ReadValue") == 0)
    {
        GVariant *options = g_variant_get_child_value(parameters, 0);
        guint16 offset = 0;
        g_variant_lookup(options, "offset", "q", &offset);
        g_variant_unref(options);
        if (offset > status_.size())
        {
            g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.InvalidOffset",
                                                       "Offset exceeds snapshot");
            return;
        }
        // BlueZ 可通过 Read Blob 的 offset 分段取得完整快照。
        g_dbus_method_invocation_return_value(invocation,
                                              g_variant_new("(@ay)", Bytes(status_.substr(offset))));
    }
    else if (std::strcmp(method, "StartNotify") == 0 || std::strcmp(method, "StopNotify") == 0)
    {
        notifying_ = std::strcmp(method, "StartNotify") == 0;
        GVariantBuilder changed;
        g_variant_builder_init(&changed, G_VARIANT_TYPE("a{sv}"));
        g_variant_builder_add(&changed, "{sv}", "Notifying", g_variant_new_boolean(notifying_));
        g_dbus_connection_emit_signal(bus_, nullptr, STATUS_PATH, "org.freedesktop.DBus.Properties",
                                      "PropertiesChanged",
                                      g_variant_new("(sa{sv}as)", CHAR_IFACE, &changed, nullptr), nullptr);
        g_dbus_method_invocation_return_value(invocation, nullptr);
        if (notifying_)
        {
            Notify("IP=" + (last_ip_.empty() ? std::string("-") : last_ip_));
            Notify("STATE=" + std::to_string(session_.State()));
        }
    }
    else
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.NotSupported",
                                                   "Read/Notify only");
    }
}

/**
 * @brief 刷新完整网络快照，并按变化或配网轮次推送短通知
 * @param ipv4 实际 IPv4 地址，未知时为空
 * @param ssid_hex 实际 SSID 的十六进制表示
 * @param gateway_error 网关同步错误文本，正常时为空
 * @return 无返回值。
 */
void BleWifiService::UpdateStatus(const std::string &ipv4, const std::string &ssid_hex,
                                  const std::string &gateway_error)
{
    const int state = session_.State();
    const int result = session_.LastResult();
    status_ = "state=" + std::string(WifiProvisioningStateName(session_.State())) +
              ";ip=" + (ipv4.empty() ? "-" : ipv4) + ";ssid_hex=" + (ssid_hex.empty() ? "-" : ssid_hex) +
              ";result=" + std::to_string(result) + ";recovery=" + std::to_string(session_.LastRecovery()) +
              ";gateway=" + (gateway_error.empty() ? "OK" : gateway_error);
    if (last_state_ != state)
    {
        Notify("STATE=" + std::to_string(state));
    }
    if (last_result_revision_ != session_.ResultRevision())
    {
        Notify("RESULT=" + std::to_string(result) + "," + std::to_string(session_.LastRecovery()));
        Notify("IP=" + (ipv4.empty() ? std::string("-") : ipv4));
    }
    else if (last_ip_ != ipv4)
    {
        Notify("IP=" + (ipv4.empty() ? std::string("-") : ipv4));
    }
    if (last_error_ != gateway_error && !gateway_error.empty())
    {
        Notify("ERR=" + gateway_error);
    }
    last_state_ = state;
    last_result_revision_ = session_.ResultRevision();
    last_ip_ = ipv4;
    last_error_ = gateway_error;
}
} // namespace voice
