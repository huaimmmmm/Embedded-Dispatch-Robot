#pragma once

// BLE Wi-Fi 配网任务模块对外 C 接口：管理独立配网线程的启停、取消、状态查询与安全回收。

#include <stdint.h>

/* =========================================================================
 * 对外宏定义（按依赖顺序排列）
 * ========================================================================= */
#define WIFI_PROVISION_LOCK_PATH "/run/voice-ble-wifi.lock"
#define WIFI_LEGACY_PID_PATH "/run/ble_wifi_autostart.pid"
#define WIFI_PROVISION_TICK_US 20000U

#ifdef __cplusplus
extern "C"
{
#endif

/* =========================================================================
 * 对外数据结构与回调类型
 * ========================================================================= */

// 保留原独立程序的三种工作模式；仅 WIFI_AUTO 会实际重启 wlan0 切网。
typedef enum
{
    WIFI_PREVIEW = 0,
    WIFI_APPLY = 1,
    WIFI_AUTO = 2
} WifiProvisioningMode;

typedef enum
{
    WIFI_STOPPED = 0,
    WIFI_STARTING = 1,
    WIFI_WAITING = 2,
    WIFI_COLLECTING = 3,
    WIFI_CONNECTING = 4,
    WIFI_VERIFYING = 5,
    WIFI_RESTORING = 6,
    WIFI_STOPPING = 7,
    WIFI_TASK_FAILED = 8,
    WIFI_AUTHORIZING = 9 // 等待网关许可，尚未修改网络配置
} WifiProvisioningState;

// 本轮配网请求结果与失败后的旧网络恢复结果分开上报。
typedef enum
{
    WIFI_CONNECTED = 0,
    WIFI_CONFIG_SAVED = 1,
    WIFI_CANCELLED = 2,
    WIFI_INPUT_TIMEOUT = 3,
    WIFI_SAVE_FAILED = 4,
    WIFI_RESTART_FAILED = 5,
    WIFI_CONNECTION_TIMEOUT = 6,
    WIFI_BACKUP_RETAINED = 7,
    WIFI_GATEWAY_DENIED = 8
} WifiProvisioningResult;

typedef enum
{
    WIFI_NO_ROLLBACK = 0,
    WIFI_RECONNECTED = 1,
    WIFI_CONFIG_REMOVED = 2,
    WIFI_RESTORE_FAILED = 3,
    WIFI_CONFIG_RESTORED = 4
} WifiRecoveryResult;

/**
 * @brief       配网结果回调：每轮配网结束时在配网工作线程中触发一次
 * @function    WifiProvisioningCallback
 * 回调内仅允许投递事件或记录日志，严禁阻塞或在回调内再次调用 Start/Stop。
 * @author      huaimin
 * @param       result      本轮配网结果
 * @param       recovery    失败后旧网络的回退恢复结果
 * @param       user_data   调用方上下文指针，须保持有效直至 StopWifiProvisioningTask() 返回
 */
typedef void (*WifiProvisioningCallback)(WifiProvisioningResult result, WifiRecoveryResult recovery,
                                         void *user_data);

/**
 * @brief       切网开始回调：仅在 WIFI_AUTO 已写入新配置、准备重启网络前触发
 * @function    WifiSwitchCallback
 * 回调内不得阻塞或停止配网任务，通常用于通知主程序暂停云端 ASR 请求。
 * @author      huaimin
 * @param       user_data   调用方上下文指针，生命周期须覆盖至 StopWifiProvisioningTask() 返回
 */
typedef void (*WifiSwitchCallback)(void *user_data);

/* =========================================================================
 * 模块对外接口函数
 * ========================================================================= */

/**
 * @brief       启动 BLE 配网任务（集成版入口，支持切网开始与结果双回调）
 * @function    StartWifiProvisioningWithEvents()
 * 须由单一主控线程串行调用 Start/Cancel/Stop；非阻塞返回，蓝牙就绪以 WIFI_WAITING 为准。
 * 需要 root 权限且无正在运行的旧任务；若上次任务失败退出，须先调用 Stop 回收后再启动。
 * @author      huaimin
 * @param       mode        配网模式（WIFI_PREVIEW / WIFI_APPLY / WIFI_AUTO）
 * @param       on_switch   切网开始通知回调，可为 nullptr
 * @param       on_result   每轮完成结果回调，可为 nullptr
 * @param       user_data   透传给两个回调的上下文指针，由调用方持有
 * @return      1 成功创建配网工作线程；0 参数非法、权限不足、任务已运行或创建线程失败
 */
int32_t StartWifiProvisioningWithEvents(WifiProvisioningMode mode, WifiSwitchCallback on_switch,
                                        WifiProvisioningCallback on_result, void *user_data);

/**
 * @brief       启动 BLE 配网任务（独立程序与单测兼容入口，不监听切网开始事件）
 * @function    StartWifiProvisioningTask()
 * 由主控线程调用；每台设备同一时刻只允许运行一个配网任务。
 * @author      huaimin
 * @param       mode        配网模式
 * @param       callback    每轮完成结果回调，可为 nullptr
 * @param       user_data   透传给 callback 的上下文指针
 * @return      1 成功创建工作线程；0 重复启动或启动失败
 */
int32_t StartWifiProvisioningTask(WifiProvisioningMode mode, WifiProvisioningCallback callback,
                                  void *user_data);

/**
 * @brief       获取当前配网任务状态快照（线程安全，原子读取）
 * @function    GetWifiProvisioningState()
 * 若状态变为 WIFI_TASK_FAILED，主控线程仍须调用 StopWifiProvisioningTask() 回收线程句柄。
 * @author      huaimin
 * @return      当前 WifiProvisioningState 状态值
 */
WifiProvisioningState GetWifiProvisioningState(void);

/**
 * @brief       查询配网工作线程是否处于活跃状态（非 STOPPED 且非 TASK_FAILED）
 * @function    IsWifiProvisioningTaskRunning()
 * 线程安全；返回 0 后若此前启动过任务，仍需调用 StopWifiProvisioningTask() 完成 join。
 * @author      huaimin
 * @return      1 正在启动、运行或停止清理中；0 已停止或异常退出待回收
 */
int32_t IsWifiProvisioningTaskRunning(void);

/**
 * @brief       请求取消当前正在进行的单轮配网，不影响后续新手机连接
 * @function    CancelWifiProvisioning()
 * 线程安全、非阻塞；仅对当前活跃轮次生效，不会误取消下一轮连接。
 * @author      huaimin
 * @return      1 已提交取消请求；0 当前没有可取消的活跃轮次
 */
int32_t CancelWifiProvisioning(void);

/**
 * @brief       异步请求配网工作线程开始安全停止（非阻塞）
 * @function    RequestWifiProvisioningStop()
 * 仅置位停止标志，主控线程可继续响应终端命令；最终仍须调用 StopWifiProvisioningTask() 回收。
 * @author      huaimin
 */
void RequestWifiProvisioningStop(void);

/**
 * @brief       停止 BLE 配网任务并阻塞等待线程退出与全部资源回收
 * @function    StopWifiProvisioningTask()
 * 仅允许由管理配网任务的主控线程调用（禁止工作线程自调防死锁）；支持重复调用。
 * 若当前正在执行 Wi-Fi 切换，本函数会阻塞至蓝牙注销及旧网络回退验证全部完成。
 * @author      huaimin
 * @return      1 任务已停止且清理成功（或任务尚未启动）；0 调用线程错误或清理/回退失败
 */
int32_t StopWifiProvisioningTask(void);

/**
 * @brief       将配网状态枚举转换为固定英文可读名称（不含手机提交的敏感信息）
 * @function    WifiProvisioningStateName()
 * @author      huaimin
 * @param       state   目标配网状态枚举
 * @return      指向模块静态只读字符串的指针，调用方无需释放
 */
const char *WifiProvisioningStateName(WifiProvisioningState state);

#ifdef __cplusplus
}
#endif
