#include "board_wifi_backend.h"
#include "logger.h"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <glib.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char **environ;

namespace voice
{
namespace
{
// Wi-Fi 配置文件路径、接口名与子进程超时常量（按用途分组）。
constexpr char kWifiConfigPath[] = "/boot/wpa_supplicant.conf";
constexpr char kWifiBackupPath[] = "/boot/wpa_supplicant.conf.previous";
constexpr char kWifiPreviewPath[] = "/root/ble-wifi.preview.conf";
constexpr char kWifiInterfaceName[] = "wlan0";
constexpr char kWifiServiceScript[] = "/etc/init.d/S30wifi";
constexpr size_t kWifiConfigBufferBytes = 512;
constexpr size_t kSsidKeyPrefixLen = 6; // "\nssid=" 长度
constexpr int64_t kWifiRestartTimeoutSec = 30;
constexpr uint32_t kStdFdCount = 3;
constexpr char kAsciiEscapeChar = 27;

/**
 * @brief       将 wpa_cli 输出的转义 SSID 还原为原始字节序列
 * @function    DecodeSsid()
 *
 *              wpa_cli 会将中文等非 ASCII 字节格式化为 \xHH 形式，
 *              与目标 SSID 逐字节比对前必须先还原。
 *
 * @author      huaimin
 * @param       text  wpa_cli 返回的原始 ssid 字段字符串
 * @return      还原后的原始 SSID 字节串
 */
std::string DecodeSsid(const std::string &text)
{
    std::string result;

    // 逐字符扫描，遇到反斜杠转义序列时还原为对应字节。
    for (size_t i = 0; i < text.size(); ++i)
    {
        if ((text[i] == '\\') && ((i + 1) < text.size()))
        {
            const char escaped = text[++i];

            // 优先解析 \xHH 十六进制转义字节。
            if ((escaped == 'x') && ((i + 2) < text.size()))
            {
                const int32_t high = g_ascii_xdigit_value(text[i + 1]);
                const int32_t low = g_ascii_xdigit_value(text[i + 2]);
                if ((high >= 0) && (low >= 0))
                {
                    result.push_back(static_cast<char>((high << 4) | low));
                    i += 2;
                    continue;
                }
            }

            // 还原常见控制字符转义；其余字符按字面值保留。
            if (escaped == 'n')
            {
                result.push_back('\n');
            }
            else if (escaped == 'r')
            {
                result.push_back('\r');
            }
            else if (escaped == 't')
            {
                result.push_back('\t');
            }
            else if (escaped == 'e')
            {
                result.push_back(kAsciiEscapeChar);
            }
            else
            {
                result.push_back(escaped);
            }
        }
        else
        {
            result.push_back(text[i]);
        }
    }

    return result;
}

/**
 * @brief       查询 wlan0 当前已关联热点的原始 SSID
 * @function    AssociatedSsid()
 *
 *              固定调用 `wpa_cli -i wlan0 status`，绝不将外部输入拼入命令行，
 *              避免命令注入风险。仅当 wpa_state=COMPLETED 时返回 SSID。
 *
 * @author      huaimin
 * @return      当前已关联的 SSID；未关联或查询失败时返回空字符串
 */
std::string AssociatedSsid()
{
    gchar *text = nullptr;
    gint status = 0;

    // 组装固定参数数组并同步执行 wpa_cli status。
    char command[] = "wpa_cli";
    char option[] = "-i";
    char device[] = "wlan0";
    char query[] = "status";
    gchar *argv[] = {command, option, device, query, nullptr};

    const auto flags = static_cast<GSpawnFlags>(G_SPAWN_SEARCH_PATH | G_SPAWN_STDERR_TO_DEV_NULL);
    const bool spawn_succeeded =
        g_spawn_sync(nullptr, argv, nullptr, flags, nullptr, nullptr, &text, nullptr, &status, nullptr);

    // 拷贝标准输出并在前后补换行，便于整行关键字匹配。
    std::string output;
    if (spawn_succeeded && (status == 0) && (text != nullptr))
    {
        output = std::string("\n") + text + "\n";
    }
    g_free(text);

    // 确认状态为 COMPLETED 并提取 ssid= 对应行。
    const size_t start = output.find("\nssid=");
    if ((start == std::string::npos) || (output.find("\nwpa_state=COMPLETED\n") == std::string::npos))
    {
        return {};
    }

    const size_t offset = start + kSsidKeyPrefixLen;
    const size_t line_end = output.find('\n', offset);
    return DecodeSsid(output.substr(offset, line_end - offset));
}

/**
 * @brief       检查 wlan0 网卡是否已获取到非零 IPv4 地址
 * @function    HasWifiAddress()
 *
 *              仅检测 wlan0 接口上的 AF_INET 地址，避免误把 USB 网卡地址当作 Wi-Fi 已连通。
 *
 * @author      huaimin
 * @return      true  wlan0 已存在有效非零 IPv4 地址
 *              false 未找到有效地址或 getifaddrs 调用失败
 */
bool HasWifiAddress()
{
    ifaddrs *addresses = nullptr;
    if (getifaddrs(&addresses) != 0)
    {
        return false;
    }

    // 遍历系统网卡列表，查找 wlan0 的非零 IPv4 地址。
    bool found = false;
    for (ifaddrs *item = addresses; item != nullptr; item = item->ifa_next)
    {
        if ((item->ifa_addr != nullptr) && (item->ifa_addr->sa_family == AF_INET) &&
            (item->ifa_name != nullptr) && (std::strcmp(item->ifa_name, kWifiInterfaceName) == 0))
        {
            const auto *addr = reinterpret_cast<const sockaddr_in *>(item->ifa_addr);
            if (addr->sin_addr.s_addr != INADDR_ANY)
            {
                found = true;
                break;
            }
        }
    }

    freeifaddrs(addresses);
    return found;
}

/**
 * @brief       将缓冲区全部字节写入文件描述符，自动处理 EINTR 与短写
 * @function    WriteAll()
 * @author      huaimin
 * @param       fd      已打开的可写文件描述符
 * @param       data    待写入数据首地址
 * @param       length  待写入字节数
 * @return      TRUE  全部字节写入完成
 *              FALSE 发生不可恢复写错误
 */
gboolean WriteAll(int fd, const char *data, gsize length)
{
    while (length != 0)
    {
        const ssize_t count = write(fd, data, length);
        if ((count < 0) && (errno == EINTR))
        {
            continue;
        }
        if (count <= 0)
        {
            return FALSE;
        }
        data += count;
        length -= static_cast<gsize>(count);
    }

    return TRUE;
}

/**
 * @brief       安全擦除并释放包含明文 Wi-Fi 密码的 GString 缓冲区
 * @function    FreeSecretConfig()
 *
 *              通过 volatile 指针逐字节清零，防止编译器优化掉密码擦除逻辑。
 *
 * @author      huaimin
 * @param       config  待擦除并释放的 GString 指针（不可为空）
 */
void FreeSecretConfig(GString *config)
{
    volatile char *secret = config->str;
    for (gsize i = 0; i < config->len; ++i)
    {
        secret[i] = 0;
    }

    g_string_free(config, TRUE);
}
} // namespace

/**
 * @brief       生成并原子落盘 wpa_supplicant 配置文件
 * @function    Save()
 *
 *              支持三种配网模式：WIFI_PREVIEW 仅写入预览路径；WIFI_APPLY 仅在目标文件
 *              不存在时创建；WIFI_AUTO 会先将旧配置重命名为备份文件，再通过同目录临时文件
 *              write + fsync + rename 原子替换，失败时自动尝试回滚旧配置。
 *              函数退出前无论成功与否都会擦除内存中的明文密码。
 *
 * @author      huaimin
 * @param       mode      配网写入模式（预览 / 仅创建 / 自动切网）
 * @param       ssid      目标热点 SSID（原始字节串）
 * @param       password  目标热点明文密码（以 '\0' 结尾）
 * @return      true  配置写入并落盘成功
 *              false 前置校验、写盘或原子替换失败
 */
bool BoardWifiBackend::Save(WifiProvisioningMode mode, const std::string &ssid, const char *password)
{
    // 1. 解析模式参数并检查目标文件与备份路径状态，防止覆盖未处理的旧配置。
    const bool auto_mode = (mode == WIFI_AUTO);
    const bool apply_mode = (mode != WIFI_PREVIEW);
    const auto *wifi_ssid = reinterpret_cast<const uint8_t *>(ssid.data());
    const size_t wifi_ssid_len = ssid.size();
    const size_t wifi_pass_len = std::strlen(password);
    const char *target = apply_mode ? kWifiConfigPath : kWifiPreviewPath;

    target_ssid_ = ssid;
    previous_ssid_.clear();
    had_previous_ = false;

    if (apply_mode && !auto_mode && (access(target, F_OK) == 0))
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Config already exists; refusing to overwrite %s",
                    target);
        return false;
    }
    if (auto_mode && ((access(kWifiBackupPath, F_OK) == 0) || (errno != ENOENT)))
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Cannot confirm backup path is free: %s",
                    kWifiBackupPath);
        return false;
    }

    // 2. 自动切网且已有旧配置时，先记录当前关联 SSID 供失败回滚验证使用。
    if (auto_mode && (access(target, F_OK) == 0))
    {
        previous_ssid_ = AssociatedSsid();
    }

    // 3. 预分配定长缓冲区构造 wpa_supplicant 文本，避免扩容复制明文密码。
    GString *config = g_string_sized_new(kWifiConfigBufferBytes);
    g_string_append(config, "ctrl_interface=/var/run/wpa_supplicant\nnetwork={\n    ssid=");
    for (size_t i = 0; i < wifi_ssid_len; ++i)
    {
        g_string_append_printf(config, "%02x", static_cast<uint32_t>(wifi_ssid[i]));
    }
    g_string_append(config, "\n    psk=\"");
    for (size_t i = 0; i < wifi_pass_len; ++i)
    {
        if ((password[i] == '\\') || (password[i] == '"'))
        {
            g_string_append_c(config, '\\');
        }
        g_string_append_c(config, password[i]);
    }
    g_string_append(config, "\"\n}\n");

    // 4. 在同目录创建仅 root 可读写的临时文件，写入后强制 fsync 落盘。
    gchar *temp_path = g_strdup_printf("%s.tmp.%ld", target, static_cast<long>(getpid()));
    const int fd = open(temp_path, O_WRONLY | O_CLOEXEC | O_CREAT | O_EXCL, 0600);
    if (fd < 0)
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Cannot create Wi-Fi config: %s", g_strerror(errno));
        FreeSecretConfig(config);
        g_free(temp_path);
        return false;
    }

    gboolean ok = WriteAll(fd, config->str, config->len);
    int saved_errno = 0;
    if (ok && (fsync(fd) != 0))
    {
        ok = FALSE;
    }
    if (!ok)
    {
        saved_errno = errno;
    }
    if ((close(fd) != 0) && ok)
    {
        ok = FALSE;
        saved_errno = errno;
    }

    // 5. 自动切网模式下先备份旧配置，再原子重命名临时文件到目标路径。
    if (ok && auto_mode && (access(target, F_OK) == 0))
    {
        if (rename(target, kWifiBackupPath) != 0)
        {
            ok = FALSE;
            saved_errno = errno;
        }
        else
        {
            had_previous_ = true;
        }
    }
    if (ok && (rename(temp_path, target) != 0))
    {
        ok = FALSE;
    }
    if (!ok && (saved_errno == 0))
    {
        saved_errno = errno;
    }

    // 6. 写盘或替换失败时删除临时文件并尝试恢复旧配置；成功则记录落盘路径。
    if (!ok)
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Cannot save Wi-Fi config: %s",
                    g_strerror(saved_errno));
        unlink(temp_path);
        if (had_previous_ && (rename(kWifiBackupPath, kWifiConfigPath) != 0))
        {
            logger::Log(logger::Level::ERROR, "PROVISION", "Cannot restore old Wi-Fi config: %s",
                        g_strerror(errno));
        }
    }
    else
    {
        logger::Log(logger::Level::INFO, "PROVISION", "Config written to %s", target);
    }

    // 7. 成功与失败共用统一清理路径，确保明文密码立即擦除。
    FreeSecretConfig(config);
    g_free(temp_path);
    return ok != FALSE;
}

/**
 * @brief       异步启动 S30wifi restart 子进程
 * @function    BeginRestart()
 *
 *              使用 posix_spawn 在独立进程组中拉起 /etc/init.d/S30wifi restart，
 *              并将标准输入输出重定向到 /dev/null，防止终端 Ctrl+C 误杀子进程或阻塞管道。
 *              同时记录 30 秒超时截止时间，供 PollRestart() 兜底终止卡死脚本。
 *
 * @author      huaimin
 * @return      true  子进程已成功启动
 *              false 上一次重启仍在进行或 posix_spawn 启动失败
 */
bool BoardWifiBackend::BeginRestart()
{
    // 禁止并发启动多个 Wi-Fi 重启脚本。
    if (restart_pid_ > 0)
    {
        return false;
    }

    // 初始化 posix_spawn 文件动作与属性结构。
    char service[] = "/etc/init.d/S30wifi";
    char restart[] = "restart";
    char *argv[] = {service, restart, nullptr};

    posix_spawn_file_actions_t files;
    posix_spawnattr_t attrs;
    if (posix_spawn_file_actions_init(&files) != 0)
    {
        return false;
    }
    if (posix_spawnattr_init(&attrs) != 0)
    {
        posix_spawn_file_actions_destroy(&files);
        return false;
    }

    // 配置独立进程组并将标准描述符 0/1/2 重定向至 /dev/null。
    int error = posix_spawnattr_setflags(&attrs, POSIX_SPAWN_SETPGROUP);
    if (error == 0)
    {
        error = posix_spawnattr_setpgroup(&attrs, 0);
    }
    for (uint32_t fd = 0; (fd < kStdFdCount) && (error == 0); ++fd)
    {
        error = posix_spawn_file_actions_addopen(&files, static_cast<int>(fd), "/dev/null", O_RDWR, 0);
    }

    // 拉起子进程并立即释放 posix_spawn 临时属性。
    pid_t pid = -1;
    if (error == 0)
    {
        error = posix_spawn(&pid, kWifiServiceScript, &files, &attrs, argv, environ);
    }
    posix_spawnattr_destroy(&attrs);
    posix_spawn_file_actions_destroy(&files);

    if (error != 0)
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Cannot start S30wifi: %s", std::strerror(error));
        return false;
    }

    // 记录子进程 PID 与 30 秒超时截止点。
    restart_pid_ = pid;
    restart_deadline_ = g_get_monotonic_time() + (kWifiRestartTimeoutSec * G_USEC_PER_SEC);
    logger::Log(logger::Level::INFO, "PROVISION", "S30wifi restart started, pid=%ld", static_cast<long>(pid));
    return true;
}

/**
 * @brief       非阻塞轮询 S30wifi 重启子进程状态
 * @function    PollRestart()
 *
 *              使用 waitpid(WNOHANG) 检查子进程是否退出；若超过 30 秒仍未结束，
 *              先向整个进程组发送 SIGKILL（失败则退回单进程 SIGKILL）防止僵尸阻塞。
 *
 * @author      huaimin
 * @return      Restart::Pending 子进程仍在执行中
 *              Restart::Success 子进程在超时前以退出码 0 正常结束
 *              Restart::Failed  无活动子进程、超时被杀或返回非零退出码
 */
WifiBackend::Restart BoardWifiBackend::PollRestart()
{
    if (restart_pid_ <= 0)
    {
        return Restart::Failed;
    }

    // 非阻塞查询子进程退出状态；遇到信号中断继续视为运行中。
    int status = 0;
    const pid_t result = waitpid(restart_pid_, &status, WNOHANG);
    if ((result < 0) && (errno == EINTR))
    {
        return Restart::Pending;
    }

    // 子进程尚未退出时检查是否达到超时截止线。
    if (result == 0)
    {
        if ((restart_deadline_ != 0) && (g_get_monotonic_time() >= restart_deadline_))
        {
            logger::Log(logger::Level::ERROR, "PROVISION", "S30wifi restart timed out");
            if (kill(-restart_pid_, SIGKILL) != 0)
            {
                kill(restart_pid_, SIGKILL);
            }
            restart_deadline_ = 0;
        }
        return Restart::Pending;
    }

    // 回收完毕，重置 PID 并根据退出码与超时标志判定最终结果。
    restart_pid_ = -1;
    const bool normal_ok =
        (result > 0) && (restart_deadline_ != 0) && WIFEXITED(status) && (WEXITSTATUS(status) == 0);
    return normal_ok ? Restart::Success : Restart::Failed;
}

/**
 * @brief       验证 wlan0 是否已连接到目标热点（或回滚后的旧热点）并拿到 IPv4
 * @function    Connected()
 *
 *              当回滚前旧热点原本未关联（previous_ssid_ 为空）时，
 *              仅要求 wlan0 已关联任意有效热点且获取到非零 IPv4 地址。
 *
 * @author      huaimin
 * @param       previous  true 验证回滚后的旧热点；false 验证本次新配网热点
 * @return      true  热点匹配且 wlan0 已获取有效 IPv4 地址
 *              false 尚未连通或关联热点不匹配
 */
bool BoardWifiBackend::Connected(bool previous)
{
    const std::string current = AssociatedSsid();
    const std::string &expected = previous ? previous_ssid_ : target_ssid_;

    return !current.empty() && (expected.empty() || (current == expected)) && HasWifiAddress();
}

/**
 * @brief       回滚本轮配网对配置文件的修改
 * @function    Restore()
 *
 *              若本轮存在旧配置备份，则将备份原子移回主配置路径；
 *              若原本无配置文件，则删除本轮新建的配置文件。
 *              恢复失败时保留备份文件，防止下一轮配网将其覆盖。
 *
 * @author      huaimin
 * @return      true  配置回滚成功
 *              false 重命名或删除操作失败
 */
bool BoardWifiBackend::Restore()
{
    const bool restored =
        had_previous_ ? (rename(kWifiBackupPath, kWifiConfigPath) == 0) : (unlink(kWifiConfigPath) == 0);
    if (!restored)
    {
        logger::Log(logger::Level::ERROR, "PROVISION", "Rollback failed: %s", std::strerror(errno));
    }

    return restored;
}

/**
 * @brief       提交新配置并删除本轮保留的旧配置备份
 * @function    Commit()
 *
 *              仅在新热点验证连通后调用；若本轮没有旧配置备份则直接返回 true。
 *
 * @author      huaimin
 * @return      true  备份已清除或无需清除
 *              false 删除旧备份文件失败
 */
bool BoardWifiBackend::Commit()
{
    return !had_previous_ || (unlink(kWifiBackupPath) == 0);
}
} // namespace voice
