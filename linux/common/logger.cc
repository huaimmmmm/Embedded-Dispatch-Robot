// 统一应用日志模块实现：使用进程启动后的单调时钟计时并串行输出到 stderr。
#include "logger.h"

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace logger
{
namespace
{

const auto g_started_time = std::chrono::steady_clock::now();
std::atomic<Level> g_minimum_level{Level::INFO};
std::mutex g_output_mutex;

/**
 * @brief       将日志级别枚举映射为固定显示名称
 * @function    LevelName()
 * @author      huaimin
 * @param       level   日志级别枚举
 * @return      级别字符串常量
 */
const char *LevelName(Level level)
{
    switch (level)
    {
    case Level::DEBUG:
        return "DEBUG";
    case Level::INFO:
        return "INFO";
    case Level::WARN:
        return "WARN";
    case Level::ERROR:
        return "ERROR";
    }
    return "UNKNOWN";
}

} // namespace

/**
 * @brief       更新全局最低日志级别，工作线程随后按新级别过滤输出
 * @function    SetMinimumLevel()
 * @author      huaimin
 * @param       level   目标最低日志级别
 */
void SetMinimumLevel(Level level)
{
    g_minimum_level.store(level);
}

/**
 * @brief       解析 XML 配置中的日志级别字符串；无效输入不修改输出参数
 * @function    ParseLevel()
 * @author      huaimin
 * @param       value   级别字符串
 * @param       level   输出枚举指针
 * @return      true 解析成功；false 无效参数或未知级别
 */
bool ParseLevel(const char *value, Level *level)
{
    if ((value == nullptr) || (level == nullptr))
    {
        return false;
    }

    if (std::strcmp(value, "DEBUG") == 0)
    {
        *level = Level::DEBUG;
    }
    else if (std::strcmp(value, "INFO") == 0)
    {
        *level = Level::INFO;
    }
    else if (std::strcmp(value, "WARN") == 0)
    {
        *level = Level::WARN;
    }
    else if (std::strcmp(value, "ERROR") == 0)
    {
        *level = Level::ERROR;
    }
    else
    {
        return false;
    }

    return true;
}

/**
 * @brief       串行输出一条带单调时间戳、级别与模块名的应用日志
 * @function    Log()
 * 时间戳读取与 stderr 写入在同一互斥锁内完成，确保多线程日志不交错且时间单调递增。
 * @author      huaimin
 * @param       level   日志级别
 * @param       module  模块名字符串
 * @param       format  printf 风格格式串
 */
void Log(Level level, const char *module, const char *format, ...)
{
    // 级别过滤与入参保护
    if ((level < g_minimum_level.load()) || (module == nullptr) || (format == nullptr))
    {
        return;
    }

    // 持锁获取单调时间并完整写出日志行
    std::lock_guard<std::mutex> lock(g_output_mutex);
    const auto elapsed = std::chrono::steady_clock::now() - g_started_time;
    const double seconds = std::chrono::duration<double>(elapsed).count();

    std::fprintf(stderr, "[%010.3f][%s][%s] ", seconds, LevelName(level), module);
    va_list args;
    va_start(args, format);
    std::vfprintf(stderr, format, args);
    va_end(args);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

} // namespace logger
