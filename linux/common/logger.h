#pragma once

// 统一应用日志模块对外接口：基于单调时钟计时并串行输出线程安全日志。

#include <cstdint>

namespace logger
{

/* =========================================================================
 * 对外数据结构
 * ========================================================================= */

enum class Level : uint8_t
{
    DEBUG = 0,
    INFO = 1,
    WARN = 2,
    ERROR = 3
};

/* =========================================================================
 * 模块对外接口函数
 * ========================================================================= */

/**
 * @brief       设置全局最低日志输出级别（默认 INFO），建议在启动工作线程前调用
 * @function    SetMinimumLevel()
 * @author      huaimin
 * @param       level   新的最低日志级别
 */
void SetMinimumLevel(Level level);

/**
 * @brief       将配置文件中的大写日志级别字符串解析为 Level 枚举
 * @function    ParseLevel()
 * @author      huaimin
 * @param       value   级别文本（DEBUG / INFO / WARN / ERROR），不可为空
 * @param       level   输出枚举指针，不可为空；解析失败时不修改
 * @return      true 识别成功；false 参数为空或未知级别
 */
bool ParseLevel(const char *value, Level *level);

/**
 * @brief       输出带单调时间戳、级别和模块名的线程安全诊断日志
 * @function    Log()
 * 严禁传入密钥等敏感信息，且不得在信号处理函数或持有音频共享锁期间调用。
 * @author      huaimin
 * @param       level   日志级别
 * @param       module  固定模块名，不可为空
 * @param       format  printf 格式串，不可为空
 */
void Log(Level level, const char *module, const char *format, ...);

} // namespace logger
