#pragma once
#include <string>

namespace voice
{
struct NetworkSnapshot
{
    std::string ipv4;
    std::string ssid_hex;
};

// 查询当前 wlan0，不读密码、不启动 shell、不要求局域网拥有默认路由。
/**
 * @brief 只读采集 wlan0 的实际 IPv4 与 SSID，查询失败的字段保持为空
 * @return 网卡快照，未查询到的 IPv4 或 SSID 字段为空。
 */
NetworkSnapshot ReadNetworkSnapshot();
} // namespace voice
