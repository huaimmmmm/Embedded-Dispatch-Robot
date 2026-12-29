// BLE Wi-Fi 配网任务模块实现：独立 GLib 线程运行配网状态机，确保互斥锁与安全回退退出。
#include "wifi_provisioning_task.h"

#include "ble_wifi_service.h"
#include "board_wifi_backend.h"
#include "logger.h"
#include "network_snapshot.h"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <fcntl.h>
#include <signal.h>
#include <sys/file.h>
#include <unistd.h>

namespace
{

using logger::Level;

// 仅主控线程读写线程句柄与启动参数；跨线程共享部分均采用原子变量。
struct TaskContext
{
    GThread *thread = nullptr;
    WifiProvisioningMode mode = WIFI_PREVIEW;
    WifiProvisioningCallback callback = nullptr;
    WifiSwitchCallback on_switch = nullptr;
    void *user_data = nullptr;
    std::atomic<WifiProvisioningState> state{WIFI_STOPPED};
    std::atomic<bool> stop{false};
    std::atomic<uint32_t> active_round{0U};
    std::atomic<uint32_t> cancel_round{0U};
    bool cleanup_ok = true;
};

TaskContext g_task;

/**
 * @brief       检查旧版 S98ble_wifi 独立服务是否仍在运行，避免抢占板端蓝牙适配器
 * @function    LegacyServiceRunning()
 * @author      huaimin
 * @return      true 检测到旧服务进程存活；false 未运行
 */
bool LegacyServiceRunning()
{
    FILE *file = std::fopen(WIFI_LEGACY_PID_PATH, "r");
    if (file == nullptr)
    {
        return false;
    }

    int32_t pid = 0;
    const bool valid = (std::fscanf(file, "%d", &pid) == 1);
    std::fclose(file);

    return valid && (pid > 1) && (pid != static_cast<int32_t>(getpid())) &&
           ((kill(static_cast<pid_t>(pid), 0) == 0) || (errno == EPERM));
}

/**
 * @brief       配网轮次结束回调：记录结果日志、更新停止期清理标志并通知上层回调
 * @function    Report()
 * @author      huaimin
 * @param       result      本轮配网业务结果
 * @param       recovery    失败后的旧网络恢复结果
 */
void Report(WifiProvisioningResult result, WifiRecoveryResult recovery, void *)
{
    static const char *const kResults[] = {"connected",          "config_saved",    "cancelled",
                                           "input_timeout",      "save_failed",     "restart_failed",
                                           "connection_timeout", "backup_retained", "gateway_denied"};
    static const char *const kRecoveries[] = {"none", "reconnected", "config_removed", "restore_failed",
                                              "config_restored"};

    // 清除当前可取消轮次号并根据业务结果选择日志级别
    g_task.active_round.store(0U);
    Level level = ((result == WIFI_CONNECTED) || (result == WIFI_CONFIG_SAVED)) ? Level::INFO : Level::WARN;

    if ((recovery == WIFI_RESTORE_FAILED) || (result == WIFI_SAVE_FAILED) || (result == WIFI_BACKUP_RETAINED))
    {
        level = Level::ERROR;
        if (g_task.stop.load())
        {
            g_task.cleanup_ok = false;
        }
    }

    // 输出结果日志并透传给调用方回调
    logger::Log(level, "PROVISION", "Result=%s, recovery=%s", kResults[result], kRecoveries[recovery]);
    if (g_task.callback != nullptr)
    {
        g_task.callback(result, recovery, g_task.user_data);
    }
}

/**
 * @brief       发布当前配网状态与可取消轮次号，防止旧轮次取消请求误伤新手机
 * @function    Publish()
 * @author      huaimin
 * @param       session 配网状态机只读引用
 */
void Publish(const voice::WifiProvisioning &session)
{
    const WifiProvisioningState state = session.State();
    const bool active = (state == WIFI_AUTHORIZING) || (state == WIFI_COLLECTING) ||
                        (state == WIFI_CONNECTING) || (state == WIFI_VERIFYING);

    g_task.active_round.store(active ? session.Round() : 0U);
    if (g_task.state.exchange(state) != state)
    {
        logger::Log(Level::INFO, "PROVISION", "State=%s", WifiProvisioningStateName(state));
    }
}

/**
 * @brief       检查是否存在全局停止或针对当前轮次的取消请求
 * @function    CancelRequested()
 * @author      huaimin
 * @param       round   当前正在执行的配网轮次序号
 * @return      true 需要取消当前轮次；false 继续执行
 */
bool CancelRequested(uint32_t round)
{
    const uint32_t cancel = g_task.cancel_round.exchange(0U);
    return g_task.stop.load() || ((cancel != 0U) && (cancel == round));
}

/**
 * @brief       在配网工作线程内独占运行 BLE 服务与配网状态机，退出前完成回退与注销
 * @function    RunService()
 * @author      huaimin
 * @return      true 服务正常停止或运行健康；false 蓝牙初始化或运行中途异常
 */
bool RunService()
{
    // 创建板端网络后端、配网状态机与 BLE GATT 服务并尝试打开蓝牙
    voice::BoardWifiBackend backend;
    voice::WifiProvisioning session(backend, g_task.mode, Report, g_task.user_data, g_task.on_switch);
    voice::BleWifiService service(session);

    auto &gateway = backend.GetGatewayClient();
    voice::NetworkSnapshot network = voice::ReadNetworkSnapshot();
    gateway.UpdateNetworkAddress(network.ipv4);
    gateway.ProcessEvents(g_get_monotonic_time() / 1000);
    int64_t next_network_ms = 0;
    uint32_t network_result_revision = 0;
    bool ready = service.Open(g_task.stop);
    service.UpdateStatus(network.ipv4, network.ssid_hex, gateway.GetLastError());
    if (ready && !g_task.stop.load())
    {
        logger::Log(Level::INFO, "BLE", "NanoSecure ready, send SSID= and PASS=");
        Publish(session);
    }

    // 主事件循环：泵取 D-Bus 事件、驱动配网超时/连接状态机并响应单轮取消
    while (ready && !g_task.stop.load())
    {
        if (CancelRequested(session.Round()))
        {
            session.Cancel();
        }

        ready = service.Pump();
        if (!ready || g_task.stop.load())
        {
            break;
        }

        if (CancelRequested(session.Round()))
        {
            session.Cancel();
        }

        const int64_t now_ms = g_get_monotonic_time() / 1000;
        gateway.ProcessEvents(now_ms);
        session.Tick(now_ms, CancelRequested);
        if (now_ms >= next_network_ms || network_result_revision != session.ResultRevision())
        {
            network_result_revision = session.ResultRevision();
            network = voice::ReadNetworkSnapshot();
            next_network_ms = now_ms + 1000;
            gateway.UpdateNetworkAddress(network.ipv4);
        }
        service.UpdateStatus(network.ipv4, network.ssid_hex, gateway.GetLastError());
        Publish(session);
        g_usleep(WIFI_PROVISION_TICK_US);
    }

    // 收尾阶段：停止对外写入，注销蓝牙服务并等待在途网络切换或回退验证彻底完成
    g_task.state.store(WIFI_STOPPING);
    g_task.active_round.store(0U);
    session.Cancel();

    if (!service.Close())
    {
        g_task.cleanup_ok = false;
    }

    while (session.State() != WIFI_WAITING)
    {
        gateway.ProcessEvents(g_get_monotonic_time() / 1000);
        session.Tick(g_get_monotonic_time() / 1000);
        g_usleep(WIFI_PROVISION_TICK_US);
    }

    // 限时发送退出前的结束通知。网关必须把未确认的断连作为待核对处理。
    const int64_t finish_deadline = g_get_monotonic_time() / 1000 + 1500;
    while (gateway.HasPendingCompletion() && g_get_monotonic_time() / 1000 < finish_deadline)
    {
        gateway.ProcessEvents(g_get_monotonic_time() / 1000);
        g_usleep(WIFI_PROVISION_TICK_US);
    }
    return ready || g_task.stop.load();
}

/**
 * @brief       配网工作线程入口：获取进程独占锁、创建独立 GMainContext 并运行服务
 * @function    Worker()
 * 退出前保证释放文件锁并更新最终任务状态（WIFI_STOPPED 或 WIFI_TASK_FAILED）。
 * @author      huaimin
 * @return      固定返回 nullptr
 */
gpointer Worker(gpointer)
{
    bool service_completed = false;

    // 申请独占文件锁并排除旧版 S98 服务冲突
    const int32_t lock_fd = open(WIFI_PROVISION_LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0600);
    if ((lock_fd < 0) || (flock(lock_fd, LOCK_EX | LOCK_NB) != 0) || LegacyServiceRunning())
    {
        logger::Log(Level::ERROR, "BLE", "Cannot acquire exclusive access, check S98ble_wifi");
    }
    else
    {
        // 使用线程独占的 GMainContext，避免与主线程或系统默认上下文互相干扰
        GMainContext *context = g_main_context_new();
        g_main_context_push_thread_default(context);
        service_completed = RunService();
        g_main_context_pop_thread_default(context);
        g_main_context_unref(context);
    }

    // 释放独占文件锁并发布最终任务退出状态
    if (lock_fd >= 0)
    {
        close(lock_fd);
    }

    g_task.cleanup_ok = g_task.cleanup_ok && service_completed;
    g_task.state.store(g_task.cleanup_ok ? WIFI_STOPPED : WIFI_TASK_FAILED);
    logger::Log(g_task.cleanup_ok ? Level::INFO : Level::ERROR, "BLE", "Task exited, status=%s",
                WifiProvisioningStateName(g_task.state.load()));
    return nullptr;
}

} // namespace

/**
 * @brief       启动 BLE 配网任务（不含切网开始事件回调的兼容入口）
 * @function    StartWifiProvisioningTask()
 * @author      huaimin
 * @param       mode        配网模式
 * @param       callback    每轮完成结果回调，可为 nullptr
 * @param       user_data   透传上下文指针
 * @return      1 启动成功；0 启动失败或已有任务运行
 */
int32_t StartWifiProvisioningTask(WifiProvisioningMode mode, WifiProvisioningCallback callback,
                                  void *user_data)
{
    return StartWifiProvisioningWithEvents(mode, nullptr, callback, user_data);
}

/**
 * @brief       启动 BLE 配网工作线程，非阻塞返回；启动进度由 GetWifiProvisioningState() 查询
 * @function    StartWifiProvisioningWithEvents()
 * 仅允许由主控线程调用；要求 root 权限且当前无未回收任务。
 * @author      huaimin
 * @param       mode        配网模式
 * @param       on_switch   切网开始回调，可为 nullptr
 * @param       callback    结果回调，可为 nullptr
 * @param       user_data   透传上下文指针
 * @return      1 线程创建成功；0 参数非法、权限不足、重复启动或线程创建失败
 */
int32_t StartWifiProvisioningWithEvents(WifiProvisioningMode mode, WifiSwitchCallback on_switch,
                                        WifiProvisioningCallback callback, void *user_data)
{
    // 校验无未回收线程、具备 root 权限且模式合法
    if ((g_task.thread != nullptr) || (geteuid() != 0U) ||
        ((mode != WIFI_PREVIEW) && (mode != WIFI_APPLY) && (mode != WIFI_AUTO)))
    {
        return 0;
    }

    // 初始化本轮任务参数与原子状态标志
    g_task.mode = mode;
    g_task.on_switch = on_switch;
    g_task.callback = callback;
    g_task.user_data = user_data;
    g_task.cleanup_ok = true;
    g_task.active_round.store(0U);
    g_task.cancel_round.store(0U);
    g_task.stop.store(false);
    g_task.state.store(WIFI_STARTING);

    // 拉起独立 GLib 工作线程，失败时复位状态为 STOPPED
    GError *error = nullptr;
    g_task.thread = g_thread_try_new("wifi-provision", Worker, nullptr, &error);
    if (g_task.thread == nullptr)
    {
        logger::Log(Level::ERROR, "PROVISION", "Cannot start worker: %s",
                    (error != nullptr) ? error->message : "unknown error");
        g_clear_error(&error);
        g_task.state.store(WIFI_STOPPED);
        return 0;
    }

    return 1;
}

/**
 * @brief       原子读取最近一次发布的配网任务状态
 * @function    GetWifiProvisioningState()
 * @author      huaimin
 * @return      当前任务状态枚举
 */
WifiProvisioningState GetWifiProvisioningState(void)
{
    return g_task.state.load();
}

/**
 * @brief       查询配网工作线程是否仍处于活跃状态
 * @function    IsWifiProvisioningTaskRunning()
 * @author      huaimin
 * @return      1 活跃中；0 已停止或失败待回收
 */
int32_t IsWifiProvisioningTaskRunning(void)
{
    const WifiProvisioningState state = GetWifiProvisioningState();
    return ((state != WIFI_STOPPED) && (state != WIFI_TASK_FAILED)) ? 1 : 0;
}

/**
 * @brief       仅提交当前活跃轮次的取消请求，不在主控线程直接操作蓝牙或文件
 * @function    CancelWifiProvisioning()
 * @author      huaimin
 * @return      1 已提交取消；0 无活跃轮次可取消
 */
int32_t CancelWifiProvisioning(void)
{
    const uint32_t round = g_task.active_round.load();
    if (round == 0U)
    {
        return 0;
    }

    g_task.cancel_round.store(round);
    return 1;
}

/**
 * @brief       异步置位停止标志，通知配网线程开始安全清理与回退
 * @function    RequestWifiProvisioningStop()
 * @author      huaimin
 */
void RequestWifiProvisioningStop(void)
{
    g_task.stop.store(true);
}

/**
 * @brief       停止 BLE 配网任务并阻塞等待工作线程完成蓝牙注销、网络回退及资源释放
 * @function    StopWifiProvisioningTask()
 * 支持重复调用；仅允许由管理配网任务的主控线程调用，防止工作线程自等待造成死锁。
 * 若停止时正处于 Wi-Fi 切换阶段，将阻塞至网络回退流程结束。
 * @author      huaimin
 * @return      1 任务已停止且清理成功，或任务尚未启动；0 调用线程错误或清理失败
 */
int32_t StopWifiProvisioningTask(void)
{
    // 任务尚未启动或已经完成回收，直接返回成功
    if (g_task.thread == nullptr)
    {
        return 1;
    }

    // 禁止工作线程等待自身退出，避免发生死锁
    if (g_task.thread == g_thread_self())
    {
        return 0;
    }

    // 通知 BLE 工作线程停止，并等待蓝牙注销、网络回退及句柄回收完成
    RequestWifiProvisioningStop();
    g_thread_join(g_task.thread);

    // 清空线程句柄及回调上下文，防止下次启动误用陈旧指针
    g_task.thread = nullptr;
    g_task.callback = nullptr;
    g_task.on_switch = nullptr;
    g_task.user_data = nullptr;

    // 复位状态并返回本次清理结果
    g_task.state.store(WIFI_STOPPED);
    return g_task.cleanup_ok ? 1 : 0;
}

/**
 * @brief       将配网状态枚举映射为固定英文日志名称
 * @function    WifiProvisioningStateName()
 * @author      huaimin
 * @param       state   目标配网状态
 * @return      静态常量字符串
 */
const char *WifiProvisioningStateName(WifiProvisioningState state)
{
    static const char *const kNames[] = {"Stopped",    "Starting",   "WaitingForCredentials",
                                         "Collecting", "Connecting", "Verifying",
                                         "Restoring",  "Stopping",   "Failed",
                                         "Authorizing"};
    const uint32_t index = static_cast<uint32_t>(state);
    return (index < G_N_ELEMENTS(kNames)) ? kNames[index] : "Unknown";
}
