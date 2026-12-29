#include "network_snapshot.h"
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <linux/wireless.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>

namespace voice
{
/**
 * @brief 只读采集 wlan0 的实际 IPv4 与 SSID，查询失败的字段保持为空
 * @return 网卡快照，未查询到的 IPv4 或 SSID 字段为空。
 */
NetworkSnapshot ReadNetworkSnapshot()
{
    NetworkSnapshot result;
    ifaddrs *list = nullptr;
    if (getifaddrs(&list) == 0)
    {
        for (auto *p = list; p != nullptr; p = p->ifa_next)
        {
            if (!p->ifa_addr || std::strcmp(p->ifa_name, "wlan0") != 0 || p->ifa_addr->sa_family != AF_INET ||
                !(p->ifa_flags & IFF_UP))
            {
                continue;
            }
            const auto *addr = reinterpret_cast<const sockaddr_in *>(p->ifa_addr);
            if (addr->sin_addr.s_addr == 0)
            {
                continue;
            }
            char ip[INET_ADDRSTRLEN]{};
            if (inet_ntop(AF_INET, &addr->sin_addr, ip, sizeof(ip)))
            {
                result.ipv4 = ip;
            }
        }
        freeifaddrs(list);
    }
    // Wireless Extensions 只用于读取实际热点名。驱动不支持时显式留空，不伪用配置文件。
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd >= 0)
    {
        char ssid[33]{};
        iwreq req{};
        std::strcpy(req.ifr_name, "wlan0");
        req.u.essid.pointer = ssid;
        req.u.essid.length = sizeof(ssid);
        if (ioctl(fd, SIOCGIWESSID, &req) == 0 && req.u.essid.flags != 0)
        {
            const size_t n = strnlen(ssid, 32);
            constexpr char hex[] = "0123456789abcdef";
            for (size_t i = 0; i < n; ++i)
            {
                const auto c = static_cast<unsigned char>(ssid[i]);
                result.ssid_hex += hex[c >> 4];
                result.ssid_hex += hex[c & 15];
            }
        }
        close(fd);
    }
    return result;
}
} // namespace voice
