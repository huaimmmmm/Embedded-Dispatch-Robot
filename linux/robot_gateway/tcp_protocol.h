#pragma once
#include "protocol.h"
#include <string>

namespace robot
{
enum class UserCommand
{
    Status,
    SetTarget,
    Start,
    Stop,
    Ping,
    Invalid
};

struct UserRequest
{
    UserCommand command = UserCommand::Invalid;
    RobotTarget target{};
};

/**
 * @brief 解析以换行分隔的终端命令，非法输入返回 Invalid 请求
 * @param line 收到或待发送的一行终端文本
 * @return 计算结果或当前状态值。
 */
UserRequest ParseCommand(const std::string &line);
} // namespace robot
