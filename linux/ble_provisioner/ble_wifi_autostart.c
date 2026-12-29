#define _POSIX_C_SOURCE 200809L
#include "wifi_provisioning_task.h"

#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// 独立配网守护进程常量（按用途分组）。
#define BLE_AUTOSTART_POLL_NS 100000000L
#define BLE_AUTOSTART_UMASK 077
#define BLE_AUTOSTART_EXIT_OK 0
#define BLE_AUTOSTART_EXIT_FAIL 1
#define BLE_AUTOSTART_EXIT_USAGE 2

static volatile sig_atomic_t g_stop_requested = 0;

/**
 * @brief       信号处理回调，仅置位全局停止标志
 * @function    RequestStop()
 *
 *              严格遵守异步信号安全约束，不在信号上下文中调用日志或清理函数，
 *              由主线程轮询标志后执行安全的蓝牙注销与资源回收。
 *
 * @author      huaimin
 * @param       signal_number  收到的 POSIX 信号编号（未使用）
 */
static void RequestStop(int signal_number)
{
    (void)signal_number;
    g_stop_requested = 1;
}

/**
 * @brief       兼容 S98ble_wifi 启动脚本的独立配网进程入口
 * @function    main()
 *
 *              支持三种运行模式：无参数为预览模式（仅写预览文件）；
 *              --apply 仅在无旧配置时写入；--auto 自动切网并执行连通性验证与失败回滚。
 *              必须以 root 权限运行，收到 SIGINT/SIGTERM 后安全停止配网线程并退出。
 *
 * @author      huaimin
 * @param       argc  命令行参数个数
 * @param       argv  命令行参数数组
 * @return      0  正常停止且清理成功
 *              1  非 root 权限、启动失败或资源清理失败
 *              2  命令行参数不合法
 */
int main(int argc, char **argv)
{
    WifiProvisioningMode mode = WIFI_PREVIEW;

    // 1. 解析命令行运行模式参数。
    if ((argc == 2) && (strcmp(argv[1], "--auto") == 0))
    {
        mode = WIFI_AUTO;
    }
    else if ((argc == 2) && (strcmp(argv[1], "--apply") == 0))
    {
        mode = WIFI_APPLY;
    }
    else if (argc != 1)
    {
        fprintf(stderr, "Usage: %s [--apply | --auto]\n", argv[0]);
        return BLE_AUTOSTART_EXIT_USAGE;
    }

    // 2. 校验 root 权限，确保有权写入 /boot/wpa_supplicant.conf 与重启网卡。
    if (geteuid() != 0)
    {
        fputs("Run as root to write Wi-Fi configuration.\n", stderr);
        return BLE_AUTOSTART_EXIT_FAIL;
    }

    // 3. 收紧默认文件权限掩码并注册优雅退出信号处理。
    umask(BLE_AUTOSTART_UMASK);
    signal(SIGINT, RequestStop);
    signal(SIGTERM, RequestStop);
    fprintf(stderr, "[INFO][BLE] mode=%s\n", (argc == 1) ? "preview" : argv[1]);

    // 4. 启动后台 BLE 配网工作线程。
    if (StartWifiProvisioningTask(mode, NULL, NULL) == 0)
    {
        return BLE_AUTOSTART_EXIT_FAIL;
    }

    // 5. 主线程低频休眠等待退出信号或后台任务自然结束。
    const struct timespec delay = {0, BLE_AUTOSTART_POLL_NS};
    while ((g_stop_requested == 0) && (IsWifiProvisioningTaskRunning() != 0))
    {
        nanosleep(&delay, NULL);
    }

    // 6. 同步等待配网线程完成蓝牙注销与资源回收。
    return (StopWifiProvisioningTask() != 0) ? BLE_AUTOSTART_EXIT_OK : BLE_AUTOSTART_EXIT_FAIL;
}
