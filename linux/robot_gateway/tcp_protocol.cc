#include "tcp_protocol.h"
#include <sstream>
#include <cstdint>

namespace robot
{
namespace
{
// 按十进制字符转换 e5，避免浮点舍入、NaN 和隐式科学计数法。
/**
 * @brief 逐位解析最多五位小数的十进制坐标，避免浮点舍入
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @param out 接收解析结果的输出对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool ParseCoordinateE5(const std::string &s, int32_t &out)
{
    if (s.empty() || s.size() > 16)
    {
        return false;
    }
    size_t i = 0;
    bool negative = false;
    if (s[i] == '-' || s[i] == '+')
    {
        negative = s[i] == '-';
        if (++i == s.size())
        {
            return false;
        }
    }
    int64_t whole = 0, frac = 0;
    size_t digits = 0;
    while (i < s.size() && s[i] >= '0' && s[i] <= '9')
    {
        whole = whole * 10 + (s[i++] - '0');
        ++digits;
        if (whole > 180)
        {
            return false;
        }
    }
    if (!digits)
    {
        return false;
    }
    unsigned count = 0;
    if (i < s.size() && s[i] == '.')
    {
        ++i;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9')
        {
            if (++count > 5)
            {
                return false;
            }
            frac = frac * 10 + (s[i++] - '0');
        }
        if (!count)
        {
            return false;
        }
    }
    if (i != s.size())
    {
        return false;
    }
    while (count++ < 5)
    {
        frac *= 10;
    }
    int64_t v = whole * 100000 + frac;
    if (negative)
    {
        v = -v;
    }
    out = static_cast<int32_t>(v);
    return true;
}
} // namespace

/**
 * @brief 解析以换行分隔的终端命令，非法输入返回 Invalid 请求
 * @param line 收到或待发送的一行终端文本
 * @return 计算结果或当前状态值。
 */
UserRequest ParseCommand(const std::string &line)
{
    UserRequest r;
    std::istringstream input(line);
    std::string cmd, a, b, extra;
    if (!(input >> cmd))
    {
        return r;
    }
    if (cmd == "SET_TARGET")
    {
        if (!(input >> a >> b) || (input >> extra) || !ParseCoordinateE5(a, r.target.lat_e5) ||
            !ParseCoordinateE5(b, r.target.lon_e5) || !robot_target_valid(&r.target))
        {
            return r;
        }
        r.command = UserCommand::SetTarget;
        return r;
    }
    if (input >> extra)
    {
        return r;
    }
    if (cmd == "STATUS")
    {
        r.command = UserCommand::Status;
    }
    else if (cmd == "START")
    {
        r.command = UserCommand::Start;
    }
    else if (cmd == "STOP")
    {
        r.command = UserCommand::Stop;
    }
    else if (cmd == "PING")
    {
        r.command = UserCommand::Ping;
    }
    return r;
}
} // namespace robot
