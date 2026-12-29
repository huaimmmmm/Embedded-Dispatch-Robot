#include "ble_wifi_service.h"
#include "ble_wifi_constants.h"
#include "logger.h"

#include <cstddef>
#include <cstdint>

namespace voice
{
namespace
{
// BlueZ D-Bus 接口名、超时与事件循环节流常量（按用途分组）。
constexpr char kGattManagerIface[] = "org.bluez.GattManager1";
constexpr char kAdvertisingIface[] = "org.bluez.LEAdvertisingManager1";
constexpr char kPropertiesIface[] = "org.freedesktop.DBus.Properties";
constexpr char kDbusServiceName[] = "org.freedesktop.DBus";
constexpr char kDbusObjectPath[] = "/org/freedesktop/DBus";
constexpr char kBluezServiceName[] = "org.bluez";
constexpr char kBluezAdapterIface[] = "org.bluez.Adapter1";
constexpr char kBluezDeviceIface[] = "org.bluez.Device1";
constexpr char kBleLocalName[] = "NanoSecure";

constexpr int32_t kDbusSyncTimeoutMs = 5000;
constexpr int32_t kDbusRegisterTimeoutMs = 10000;
constexpr uint32_t kAdapterPowerRetryMax = 10;
constexpr uint32_t kAdapterPowerRetryUs = 500000;
constexpr uint32_t kRegisterPollSleepUs = 10000;
constexpr uint32_t kPumpMaxEventsPerCall = 16;
constexpr size_t kExportObjectCount = 5;
constexpr int64_t kUsecPerMsec = 1000;

static const char introspection_xml[] = "<node>"
                                        " <interface name='org.freedesktop.DBus.ObjectManager'>"
                                        "  <method name='GetManagedObjects'>"
                                        "   <arg name='objects' type='a{oa{sa{sv}}}' direction='out'/>"
                                        "  </method>"
                                        " </interface>"
                                        " <interface name='org.bluez.GattService1'>"
                                        "  <property name='UUID' type='s' access='read'/>"
                                        "  <property name='Primary' type='b' access='read'/>"
                                        " </interface>"
                                        " <interface name='org.bluez.GattCharacteristic1'>"
                                        "  <method name='WriteValue'>"
                                        "   <arg name='value' type='ay' direction='in'/>"
                                        "   <arg name='options' type='a{sv}' direction='in'/>"
                                        "  </method>"
                                        "  <method name='ReadValue'>"
                                        "   <arg name='options' type='a{sv}' direction='in'/>"
                                        "   <arg name='value' type='ay' direction='out'/>"
                                        "  </method>"
                                        "  <method name='StartNotify'/>"
                                        "  <method name='StopNotify'/>"
                                        "  <property name='Value' type='ay' access='read'/>"
                                        "  <property name='Notifying' type='b' access='read'/>"
                                        "  <property name='UUID' type='s' access='read'/>"
                                        "  <property name='Service' type='o' access='read'/>"
                                        "  <property name='Flags' type='as' access='read'/>"
                                        " </interface>"
                                        " <interface name='org.bluez.LEAdvertisement1'>"
                                        "  <method name='Release'/>"
                                        "  <property name='Type' type='s' access='read'/>"
                                        "  <property name='LocalName' type='s' access='read'/>"
                                        " </interface>"
                                        "</node>";

// 异步注册状态上下文，仅在私有 GMainContext 所属工作线程内读写。
struct Registration
{
    bool completed = false;
    bool succeeded = false;
};

/**
 * @brief       构造返回给 BlueZ ObjectManager 的 GATT 服务与特征描述字典
 * @function    ManagedObjects()
 *
 *              沿用 NanoSecure 原有服务 UUID、特征 UUID 与 encrypt-write 权限，
 *              确保手机端配网协议完全兼容。
 *
 * @author      huaimin
 * @return      新创建的浮动 GVariant*（类型为 a{oa{sa{sv}}}），由调用方转移所有权
 */
GVariant *ManagedObjects()
{
    GVariantBuilder objects;
    GVariantBuilder interfaces;
    GVariantBuilder properties;
    g_variant_builder_init(&objects, G_VARIANT_TYPE("a{oa{sa{sv}}}"));

    // 注册主 GATT 服务对象属性。
    g_variant_builder_init(&interfaces, G_VARIANT_TYPE("a{sa{sv}}"));
    g_variant_builder_init(&properties, G_VARIANT_TYPE("a{sv}"));
    g_variant_builder_add(&properties, "{sv}", "UUID", g_variant_new_string(SERVICE_UUID));
    g_variant_builder_add(&properties, "{sv}", "Primary", g_variant_new_boolean(TRUE));
    g_variant_builder_add(&interfaces, "{s@a{sv}}", SERVICE_IFACE, g_variant_builder_end(&properties));
    g_variant_builder_add(&objects, "{o@a{sa{sv}}}", SERVICE_PATH, g_variant_builder_end(&interfaces));

    // 注册可加密写入的 GATT 特征对象属性。
    g_variant_builder_init(&interfaces, G_VARIANT_TYPE("a{sa{sv}}"));
    g_variant_builder_init(&properties, G_VARIANT_TYPE("a{sv}"));
    g_variant_builder_add(&properties, "{sv}", "UUID", g_variant_new_string(CHAR_UUID));
    g_variant_builder_add(&properties, "{sv}", "Service", g_variant_new_object_path(SERVICE_PATH));

    const gchar *flags[] = {"encrypt-write", nullptr};
    g_variant_builder_add(&properties, "{sv}", "Flags", g_variant_new_strv(flags, -1));
    g_variant_builder_add(&interfaces, "{s@a{sv}}", CHAR_IFACE, g_variant_builder_end(&properties));
    g_variant_builder_add(&objects, "{o@a{sa{sv}}}", CHAR_PATH, g_variant_builder_end(&interfaces));

    // 状态特征独立于原来的凭据写入特征。
    g_variant_builder_init(&interfaces, G_VARIANT_TYPE("a{sa{sv}}"));
    g_variant_builder_init(&properties, G_VARIANT_TYPE("a{sv}"));
    g_variant_builder_add(&properties, "{sv}", "UUID", g_variant_new_string(STATUS_UUID));
    g_variant_builder_add(&properties, "{sv}", "Service", g_variant_new_object_path(SERVICE_PATH));
    const gchar *status_flags[] = {"read", "notify", nullptr};
    g_variant_builder_add(&properties, "{sv}", "Flags", g_variant_new_strv(status_flags, -1));
    g_variant_builder_add(&properties, "{sv}", "Value",
                          g_variant_new_fixed_array(G_VARIANT_TYPE_BYTE, nullptr, 0, 1));
    g_variant_builder_add(&properties, "{sv}", "Notifying", g_variant_new_boolean(FALSE));
    g_variant_builder_add(&interfaces, "{s@a{sv}}", CHAR_IFACE, g_variant_builder_end(&properties));
    g_variant_builder_add(&objects, "{o@a{sa{sv}}}", STATUS_PATH, g_variant_builder_end(&interfaces));

    return g_variant_builder_end(&objects);
}

/**
 * @brief       D-Bus 方法调用统一分发入口
 * @function    MethodCall()
 *
 *              处理 BlueZ 发起的 GetManagedObjects、WriteValue 与广告 Release 请求；
 *              仅在工作线程私有 GMainContext 迭代期间被回调。
 *
 * @author      huaimin
 * @param       connection      D-Bus 连接句柄（未使用）
 * @param       sender          调用方总线唯一名，用于校验是否为当前 BlueZ 拥有者
 * @param       object_path     目标对象路径（未使用）
 * @param       interface_name  目标接口名
 * @param       method          调用方法名
 * @param       parameters      方法入参 GVariant
 * @param       invocation      D-Bus 应答句柄
 * @param       data            指向所属 BleWifiService 实例的指针
 */
void MethodCall(GDBusConnection *connection, const gchar *sender, const gchar *object_path,
                const gchar *interface_name, const gchar *method, GVariant *parameters,
                GDBusMethodInvocation *invocation, gpointer data)
{
    (void)connection;
    (void)object_path;

    auto &service = *static_cast<BleWifiService *>(data);

    // 按接口与方法名路由到对应处理逻辑。
    if (g_str_equal(interface_name, OM_IFACE) && g_str_equal(method, "GetManagedObjects"))
    {
        g_dbus_method_invocation_return_value(invocation,
                                              g_variant_new("(@a{oa{sa{sv}}})", ManagedObjects()));
    }
    else if (g_str_equal(interface_name, CHAR_IFACE) && g_str_equal(object_path, STATUS_PATH))
    {
        service.StatusMethod(sender, method, parameters, invocation);
    }
    else if (g_str_equal(interface_name, CHAR_IFACE) && g_str_equal(method, "WriteValue"))
    {
        service.Write(sender, parameters, invocation);
    }
    else if (g_str_equal(interface_name, ADV_IFACE) && g_str_equal(method, "Release"))
    {
        service.LostService();
        g_dbus_method_invocation_return_value(invocation, nullptr);
    }
    else
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.NotSupported",
                                                   "Unknown method");
    }
}

/**
 * @brief       D-Bus 只读属性查询统一回调
 * @function    GetProperty()
 *
 *              返回 GATT 服务、特征及 LE 广播对象的固定属性，保证手机端发现名称
 *              与写入方式与既有协议一致。
 *
 * @author      huaimin
 * @param       connection      D-Bus 连接句柄（未使用）
 * @param       sender          调用方总线名（未使用）
 * @param       object_path     对象路径（未使用）
 * @param       interface_name  属性所属接口名
 * @param       property_name   属性名称
 * @param       error           未知属性时输出的 GError
 * @param       user_data       用户透传数据（未使用）
 * @return      属性对应的 GVariant*；未知属性返回 nullptr 并填充 error
 */
GVariant *GetProperty(GDBusConnection *connection, const gchar *sender, const gchar *object_path,
                      const gchar *interface_name, const gchar *property_name, GError **error,
                      gpointer user_data)
{
    (void)connection;
    (void)sender;
    (void)object_path;
    (void)user_data;

    if (g_strcmp0(interface_name, CHAR_IFACE) == 0 && g_strcmp0(object_path, STATUS_PATH) == 0)
    {
        auto *service = static_cast<BleWifiService *>(user_data);
        if (GVariant *value = service->StatusProperty(property_name))
        {
            return value;
        }
        g_set_error(error, G_IO_ERROR, G_IO_ERROR_NOT_FOUND, "Unknown status property");
        return nullptr;
    }
    // 1. GATT 服务属性。
    if (g_strcmp0(interface_name, SERVICE_IFACE) == 0)
    {
        if (g_strcmp0(property_name, "UUID") == 0)
        {
            return g_variant_new_string(SERVICE_UUID);
        }
        if (g_strcmp0(property_name, "Primary") == 0)
        {
            return g_variant_new_boolean(TRUE);
        }
    }

    // 2. GATT 特征属性。
    if (g_strcmp0(interface_name, CHAR_IFACE) == 0)
    {
        if (g_strcmp0(property_name, "UUID") == 0)
        {
            return g_variant_new_string(CHAR_UUID);
        }
        if (g_strcmp0(property_name, "Service") == 0)
        {
            return g_variant_new_object_path(SERVICE_PATH);
        }
        if (g_strcmp0(property_name, "Flags") == 0)
        {
            const gchar *flags[] = {"encrypt-write", nullptr};
            return g_variant_new_strv(flags, -1);
        }
    }

    // 3. LE 广播属性。
    if (g_strcmp0(interface_name, ADV_IFACE) == 0)
    {
        if (g_strcmp0(property_name, "Type") == 0)
        {
            return g_variant_new_string("peripheral");
        }
        if (g_strcmp0(property_name, "LocalName") == 0)
        {
            return g_variant_new_string(kBleLocalName);
        }
    }

    g_set_error(error, G_IO_ERROR, G_IO_ERROR_NOT_FOUND, "Unknown property: %s", property_name);
    return nullptr;
}

static const GDBusInterfaceVTable kInterfaceVTable = {MethodCall, GetProperty, nullptr, {0}};

/**
 * @brief       BlueZ 生命周期与设备断连信号回调
 * @function    OnSignal()
 *
 *              监听手机蓝牙断连（Device1.Connected=false）、适配器/设备移除以及
 *              BlueZ 服务重启（NameOwnerChanged），及时触发会话取消或服务失活。
 *
 * @author      huaimin
 * @param       connection      D-Bus 连接句柄（未使用）
 * @param       sender          信号发送者（未使用）
 * @param       path            触发信号的对象路径
 * @param       interface_name  信号接口名（未使用）
 * @param       signal          信号名称
 * @param       args            信号参数 GVariant
 * @param       data            指向所属 BleWifiService 实例的指针
 */
void OnSignal(GDBusConnection *connection, const gchar *sender, const gchar *path,
              const gchar *interface_name, const gchar *signal, GVariant *args, gpointer data)
{
    (void)connection;
    (void)sender;
    (void)interface_name;

    auto &service = *static_cast<BleWifiService *>(data);

    // 处理设备属性变更，检测手机断开连接。
    if (g_str_equal(signal, "PropertiesChanged"))
    {
        const gchar *changed_iface = nullptr;
        g_variant_get_child(args, 0, "&s", &changed_iface);
        if (!g_str_equal(changed_iface, kBluezDeviceIface))
        {
            return;
        }

        GVariant *changed = g_variant_get_child_value(args, 1);
        gboolean connected = FALSE;
        if (g_variant_lookup(changed, "Connected", "b", &connected) && (connected == FALSE))
        {
            service.Disconnect(path);
        }
        g_variant_unref(changed);
    }
    // 处理对象移除：适配器消失则标记服务失活，否则按单设备断连处理。
    else if (g_str_equal(signal, "InterfacesRemoved"))
    {
        const gchar *removed = nullptr;
        g_variant_get_child(args, 0, "&o", &removed);
        if (g_str_equal(removed, ADAPTER_PATH))
        {
            service.LostService();
        }
        else
        {
            service.Disconnect(removed);
        }
    }
    // NameOwnerChanged 等其他信号说明 BlueZ 进程重启或退出，标记服务失活。
    else
    {
        service.LostService();
    }
}

/**
 * @brief       执行带固定超时的同步 D-Bus 方法调用
 * @function    Call()
 *
 *              仅用于无需回调本进程对象的方法（如查询拥有者、适配器上电与注销），
 *              防止同步阻塞导致 D-Bus 自死锁。
 *
 * @author      huaimin
 * @param       bus          已建立的系统总线连接
 * @param       destination  目标服务名或唯一名
 * @param       object       目标对象路径
 * @param       interface    目标接口名
 * @param       method       方法名
 * @param       parameters   调用入参 GVariant（所有权转移给 GLib）
 * @return      成功返回应答 GVariant*（由调用方释放）；失败返回 nullptr
 */
GVariant *Call(GDBusConnection *bus, const char *destination, const char *object, const char *interface,
               const char *method, GVariant *parameters)
{
    GError *error = nullptr;
    GVariant *reply =
        g_dbus_connection_call_sync(bus, destination, object, interface, method, parameters, nullptr,
                                    G_DBUS_CALL_FLAGS_NONE, kDbusSyncTimeoutMs, nullptr, &error);
    if (reply == nullptr)
    {
        logger::Log(logger::Level::WARN, "BLE", "%s failed: %s", method,
                    (error != nullptr) ? error->message : "unknown error");
        g_clear_error(&error);
    }

    return reply;
}

/**
 * @brief       GATT/广播异步注册完成回调
 * @function    Registered()
 *
 *              始终在发起异步调用的私有 GMainContext 内执行，回填注册结果并置 completed=true。
 *
 * @author      huaimin
 * @param       source  发起调用的 GDBusConnection 对象
 * @param       result  异步调用结果句柄
 * @param       data    指向栈上 Registration 结构的指针
 */
void Registered(GObject *source, GAsyncResult *result, gpointer data)
{
    auto &registration = *static_cast<Registration *>(data);
    GError *error = nullptr;
    GVariant *reply = g_dbus_connection_call_finish(G_DBUS_CONNECTION(source), result, &error);

    registration.succeeded = (reply != nullptr);
    if (reply != nullptr)
    {
        g_variant_unref(reply);
    }
    if (error != nullptr)
    {
        logger::Log(logger::Level::WARN, "BLE", "Registration failed: %s", error->message);
        g_error_free(error);
    }

    registration.completed = true;
}
} // namespace

/**
 * @brief       处理手机端 GATT WriteValue 写入请求
 * @function    Write()
 *
 *              校验服务可用性、调用方是否为当前 BlueZ 拥有者以及写入偏移是否为 0，
 *              拒绝截断分片写入；全程禁止在日志中输出明文 SSID/密码。
 *
 * @author      huaimin
 * @param       sender      D-Bus 调用方唯一名
 * @param       parameters  WriteValue 入参 (ay, a{sv})
 * @param       invocation  D-Bus 应答句柄
 */
void BleWifiService::Write(const char *sender, GVariant *parameters, GDBusMethodInvocation *invocation)
{
    // 1. 校验服务在线状态与调用来源，拒绝非当前 BlueZ 实例的写入。
    if (!advertising_ || lost_ || (sender == nullptr) || (owner_ != sender))
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.NotPermitted",
                                                   "Service unavailable");
        return;
    }

    // 2. 提取写入字节数组与 options 字典（device 路径与 offset）。
    GVariant *bytes = g_variant_get_child_value(parameters, 0);
    GVariant *options = g_variant_get_child_value(parameters, 1);
    const gchar *device = nullptr;
    guint16 offset = 0;
    gsize size = 0;

    g_variant_lookup(options, "offset", "q", &offset);
    const auto *value = static_cast<const uint8_t *>(g_variant_get_fixed_array(bytes, &size, 1));

    // 3. 仅接受完整单次写入（offset == 0）并转交配网状态机处理。
    WifiWrite result = WifiWrite::Invalid;
    if ((offset == 0) && g_variant_lookup(options, "device", "&o", &device))
    {
        result = session_.Receive(device, value, size, g_get_monotonic_time() / kUsecPerMsec);
    }
    g_variant_unref(options);
    g_variant_unref(bytes);

    // 4. 将状态机结果映射为标准 BlueZ D-Bus 应答。
    if (result == WifiWrite::Accepted)
    {
        g_dbus_method_invocation_return_value(invocation, nullptr);
    }
    else if (result == WifiWrite::Busy)
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.InProgress",
                                                   "Provisioning in progress");
    }
    else if (result == WifiWrite::SaveFailed)
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.Failed",
                                                   "Cannot save Wi-Fi configuration");
    }
    else
    {
        g_dbus_method_invocation_return_dbus_error(invocation, "org.bluez.Error.InvalidArguments",
                                                   "Send SSID= or PASS= in one write");
    }
}

/**
 * @brief       向 BlueZ 异步注册 GATT 应用或 LE 广播并驱动事件循环等待完成
 * @function    Register()
 *
 *              注册期间 BlueZ 会反向调用本进程的 GetManagedObjects 与 GetProperty，
 *              因此必须使用异步调用并持续 Pump() 私有事件循环。
 *              收到停止请求时立即取消调用，但仍等待回调返回后再退出，防止访问已销毁栈帧。
 *
 * @author      huaimin
 * @param       interface  BlueZ 管理器接口名
 * @param       method     注册方法名（RegisterApplication / RegisterAdvertisement）
 * @param       path       本地导出的 D-Bus 对象路径
 * @param       stop       外部停止标志，置 true 时立即取消等待
 * @return      true  远端注册成功
 *              false 注册失败、连接断开或被停止请求打断
 */
bool BleWifiService::Register(const char *interface, const char *method, const char *path,
                              const std::atomic<bool> &stop)
{
    Registration registration;
    GCancellable *cancel = g_cancellable_new();
    GVariantBuilder options;

    // 发起异步注册请求。
    g_variant_builder_init(&options, G_VARIANT_TYPE("a{sv}"));
    g_dbus_connection_call(bus_, owner_.c_str(), ADAPTER_PATH, interface, method,
                           g_variant_new("(oa{sv})", path, &options), nullptr, G_DBUS_CALL_FLAGS_NONE,
                           kDbusRegisterTimeoutMs, cancel, Registered, &registration);

    // 持续驱动本地事件循环以应答 BlueZ 回调，直到注册完成或取消回调返回。
    while (!registration.completed)
    {
        if (!Pump() || stop.load())
        {
            g_cancellable_cancel(cancel);
        }
        if (!registration.completed)
        {
            g_usleep(kRegisterPollSleepUs);
        }
    }

    g_object_unref(cancel);
    return registration.succeeded;
}

/**
 * @brief       初始化系统总线、为蓝牙适配器上电并导出注册 GATT 与广播
 * @function    Open()
 *
 *              若中途任一步骤失败或收到停止请求，返回 false，已创建的局部资源由
 *              Close() 或析构函数统一逆序清理，不遗留半注册广播。
 *
 * @author      huaimin
 * @param       stop  外部停止标志，用于随时打断上电重试与注册等待
 * @return      true  GATT 服务与 LE 广播均已就绪
 *              false 初始化失败或被停止请求中断
 */
bool BleWifiService::Open(const std::atomic<bool> &stop)
{
    // 1. 解析接口描述 XML 并建立本轮独立的系统总线连接。
    GError *error = nullptr;
    node_ = g_dbus_node_info_new_for_xml(introspection_xml, &error);
    gchar *address =
        (node_ != nullptr) ? g_dbus_address_get_for_bus_sync(G_BUS_TYPE_SYSTEM, nullptr, &error) : nullptr;
    if (address != nullptr)
    {
        const auto flags = static_cast<GDBusConnectionFlags>(G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT |
                                                             G_DBUS_CONNECTION_FLAGS_MESSAGE_BUS_CONNECTION);
        bus_ = g_dbus_connection_new_for_address_sync(address, flags, nullptr, nullptr, &error);
        g_free(address);
    }
    if (bus_ == nullptr)
    {
        logger::Log(logger::Level::ERROR, "BLE", "Cannot open system bus: %s",
                    (error != nullptr) ? error->message : "unknown error");
        g_clear_error(&error);
        return false;
    }

    // 2. 禁止总线断开时强杀整个进程，并循环重试为蓝牙适配器上电。
    g_dbus_connection_set_exit_on_close(bus_, FALSE);
    for (uint32_t attempt = 0; (attempt < kAdapterPowerRetryMax) && !stop.load(); ++attempt)
    {
        GVariant *reply =
            Call(bus_, kBluezServiceName, ADAPTER_PATH, kPropertiesIface, "Set",
                 g_variant_new("(ssv)", kBluezAdapterIface, "Powered", g_variant_new_boolean(TRUE)));
        if (reply != nullptr)
        {
            g_variant_unref(reply);
            break;
        }
        if ((attempt + 1) == kAdapterPowerRetryMax)
        {
            return false;
        }
        g_usleep(kAdapterPowerRetryUs);
    }
    if (stop.load())
    {
        return false;
    }

    // 3. 订阅 BlueZ 进程变更信号并获取当前拥有者唯一名，防止接收旧进程写入。
    subscriptions_[0] = g_dbus_connection_signal_subscribe(
        bus_, kDbusServiceName, kDbusServiceName, "NameOwnerChanged", kDbusObjectPath, kBluezServiceName,
        G_DBUS_SIGNAL_FLAGS_NONE, OnSignal, this, nullptr);

    GVariant *owner = Call(bus_, kDbusServiceName, kDbusObjectPath, kDbusServiceName, "GetNameOwner",
                           g_variant_new("(s)", kBluezServiceName));
    if (owner == nullptr)
    {
        return false;
    }

    const char *name = nullptr;
    g_variant_get(owner, "(&s)", &name);
    owner_ = name;
    g_variant_unref(owner);

    subscriptions_[1] = g_dbus_connection_signal_subscribe(bus_, owner_.c_str(), kPropertiesIface,
                                                           "PropertiesChanged", nullptr, kBluezDeviceIface,
                                                           G_DBUS_SIGNAL_FLAGS_NONE, OnSignal, this, nullptr);
    subscriptions_[2] =
        g_dbus_connection_signal_subscribe(bus_, owner_.c_str(), OM_IFACE, "InterfacesRemoved", nullptr,
                                           nullptr, G_DBUS_SIGNAL_FLAGS_NONE, OnSignal, this, nullptr);

    // 4. 在本地总线上依次导出应用、服务、特征和广播四个对象。
    const char *paths[kExportObjectCount] = {APP_PATH, SERVICE_PATH, CHAR_PATH, ADV_PATH, STATUS_PATH};
    const char *interfaces[kExportObjectCount] = {OM_IFACE, SERVICE_IFACE, CHAR_IFACE, ADV_IFACE, CHAR_IFACE};
    for (size_t i = 0; i < kExportObjectCount; ++i)
    {
        GDBusInterfaceInfo *info = g_dbus_node_info_lookup_interface(node_, interfaces[i]);
        objects_[i] =
            g_dbus_connection_register_object(bus_, paths[i], info, &kInterfaceVTable, this, nullptr, &error);
        if (objects_[i] == 0)
        {
            logger::Log(logger::Level::ERROR, "BLE", "Export failed: %s",
                        (error != nullptr) ? error->message : "unknown error");
            g_clear_error(&error);
            return false;
        }
    }

    // 5. 先注册 GATT 应用，再开启 LE 广播，确保手机连上后特征立即可用。
    registered_ = Register(kGattManagerIface, "RegisterApplication", APP_PATH, stop);
    if (!registered_ || stop.load() || lost_)
    {
        return false;
    }

    advertising_ = Register(kAdvertisingIface, "RegisterAdvertisement", ADV_PATH, stop);
    return advertising_ && !lost_;
}

/**
 * @brief       非阻塞分派当前线程私有 GMainContext 中的待处理事件
 * @function    Pump()
 *
 *              单次最多处理 kPumpMaxEventsPerCall 个事件，防止高频 BLE 写入饿死
 *              工作线程对外部停止请求的检查。
 *
 * @author      huaimin
 * @return      true  BLE 服务与 D-Bus 连接仍处于正常状态
 *              false 服务已失活或系统总线连接已关闭
 */
bool BleWifiService::Pump()
{
    GMainContext *context = g_main_context_get_thread_default();
    for (uint32_t i = 0; (i < kPumpMaxEventsPerCall) && g_main_context_iteration(context, FALSE); ++i)
    {
    }

    return !lost_ && !g_dbus_connection_is_closed(bus_);
}

/**
 * @brief       逆序撤销远端注册并释放全部本地 D-Bus 资源
 * @function    Close()
 *
 *              依次注销广播、注销 GATT 应用、退订信号、反注册本地对象并关闭总线；
 *              不关闭系统蓝牙适配器。支持幂等重复调用（析构时可安全再调）。
 *
 * @author      huaimin
 * @return      true  全部远端注销与连接关闭均成功
 *              false 至少一项远端注销或总线关闭返回错误（本地资源仍已释放）
 */
bool BleWifiService::Close()
{
    notifying_ = false;
    bool closed_successfully = true;

    if (bus_ != nullptr)
    {
        // 1. 先撤销远端广播与 GATT 注册，再解除本地监听，防止迟到回调访问已释放对象。
        const auto unregister = [&](const char *interface, const char *method, const char *path)
        {
            GVariant *reply =
                Call(bus_, owner_.c_str(), ADAPTER_PATH, interface, method, g_variant_new("(o)", path));
            if (reply != nullptr)
            {
                g_variant_unref(reply);
            }
            else
            {
                closed_successfully = false;
            }
        };

        if (advertising_)
        {
            unregister(kAdvertisingIface, "UnregisterAdvertisement", ADV_PATH);
        }
        if (registered_)
        {
            unregister(kGattManagerIface, "UnregisterApplication", APP_PATH);
        }
        advertising_ = false;
        registered_ = false;

        // 2. 无论远端注销是否成功，均释放本地信号订阅与导出对象。
        for (guint &id : subscriptions_)
        {
            if (id != 0)
            {
                g_dbus_connection_signal_unsubscribe(bus_, id);
                id = 0;
            }
        }
        for (guint &id : objects_)
        {
            if (id != 0)
            {
                g_dbus_connection_unregister_object(bus_, id);
                id = 0;
            }
        }

        // 3. 同步关闭 D-Bus 连接并释放引用。
        if (!g_dbus_connection_is_closed(bus_) && !g_dbus_connection_close_sync(bus_, nullptr, nullptr))
        {
            closed_successfully = false;
        }
        g_object_unref(bus_);
        bus_ = nullptr;

        // 4. 在对象仍有效时排空已入队的清理回调，避免销毁私有上下文时悬挂访问。
        while (g_main_context_iteration(g_main_context_get_thread_default(), FALSE))
        {
        }
    }

    // 5. 释放接口描述 XML 解析树。
    if (node_ != nullptr)
    {
        g_dbus_node_info_unref(node_);
        node_ = nullptr;
    }

    return closed_successfully;
}

/**
 * @brief       析构 BLE 配网服务，兜底回收初始化中途失败时的残留资源
 * @function    ~BleWifiService()
 * @author      huaimin
 */
BleWifiService::~BleWifiService()
{
    Close();
}
} // namespace voice
