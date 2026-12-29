#include "gateway.h"
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace
{
/**
 * @brief 解析命令行无符号整数参数，拒绝空串、非法字符与溢出
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @param value 待缩放距离或输入配置值
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
bool Number(const char *s, unsigned long &value)
{
    if (!s || !*s || *s == '-')
    {
        return false;
    }
    char *end = nullptr;
    errno = 0;
    value = std::strtoul(s, &end, 10);
    return !errno && end && !*end;
}
} // namespace

/**
 * @brief 解析启动参数并管理主程序的初始化、运行及退出
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组
 * @return 进程退出码，零表示正常结束。
 */
int main(int argc, char **argv)
{
    robot::Options options;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--help")
        {
            std::puts(
                "robot_gateway --uart /dev/ttyS1 --baud 115200 --port 9000 --uds /run/robot_gateway.sock "
                "--pc-timeout-ms 5000 (0 disables TCP inactivity timeout)");
            return 0;
        }
        if (i + 1 >= argc)
        {
            std::fprintf(stderr, "Missing value for %s\n", argv[i]);
            return 2;
        }
        const char *value = argv[++i];
        unsigned long number = 0;
        if (arg == "--uart")
        {
            options.uart = value;
        }
        else if (arg == "--uds")
        {
            options.uds = value;
        }
        else if (arg == "--port" && Number(value, number) && number > 0 && number <= 65535)
        {
            options.port = static_cast<uint16_t>(number);
        }
        else if (arg == "--pc-timeout-ms" && Number(value, number) && number <= UINT32_MAX)
        {
            options.pc_timeout_ms = static_cast<uint32_t>(number);
        }
        else if (arg == "--baud" && Number(value, number) &&
                 (number == 9600 || number == 57600 || number == 115200 || number == 230400 ||
                  number == 460800))
        {
            options.baud = static_cast<unsigned>(number);
        }
        else
        {
            std::fprintf(stderr, "Invalid option/value: %s\n", arg.c_str());
            return 2;
        }
    }
    robot::Gateway gateway(options);
    return gateway.Run();
}
