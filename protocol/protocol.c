#include "protocol.h"
#include <string.h>
#include <limits.h>

/**
 * @brief 将 16 位无符号数按小端顺序写入缓冲区
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @param v 需要编码的整数值
 * @return 无返回值。
 */
static void WriteLeU16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/**
 * @brief 从字节缓冲区读取小端 16 位无符号数
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @return 计算结果或当前状态值。
 */
static uint16_t ReadLeU16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief 将 32 位无符号数按小端顺序写入缓冲区
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @param v 需要编码的整数值
 * @return 无返回值。
 */
static void WriteLeU32(uint8_t *p, uint32_t v)
{
    unsigned i;
    for (i = 0; i < 4; ++i)
    {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

/**
 * @brief 读取小端 32 位无符号数
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @return 计算结果或当前状态值。
 */
static uint32_t ReadLeU32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/**
 * @brief 读取小端有符号数，避免超范围转换引入未定义行为
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @return 计算结果或当前状态值。
 */
static int32_t ReadLeI32(const uint8_t *p)
{
    uint32_t u = ReadLeU32(p);
    return u <= (uint32_t)INT32_MAX ? (int32_t)u : -(int32_t)(~u) - 1;
}

/**
 * @brief 按 CRC-16/IBM-3740 参数计算帧校验值
 * @param data 输入字节缓冲区
 * @param size 有效字节数
 * @return 计算结果或当前状态值。
 */
uint16_t robot_crc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xffffu;
    size_t i;
    unsigned j;
    for (i = 0; i < size; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (j = 0; j < 8; ++j)
        {
            crc = (uint16_t)((crc & 0x8000u) ? ((uint32_t)crc << 1) ^ 0x1021u : (uint32_t)crc << 1);
        }
    }
    return crc;
}

/**
 * @brief 清空帧并设置命令、序号及载荷长度，调用者随后设置会话号
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param cmd 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param len 有效载荷长度，单位字节
 * @return 参数有效并完成初始化时返回 1，否则返回 0。
 */
static int InitializeFrameHeader(RobotFrame *f, uint8_t cmd, uint16_t seq, uint8_t len)
{
    if (!f || !seq)
    {
        return 0;
    }
    memset(f, 0, sizeof(*f));
    f->command = cmd;
    f->seq = seq;
    f->length = len;
    return 1;
}

/**
 * @brief 检查 e5 定点经纬度是否处于合法地理范围
 * @param t 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_target_valid(const RobotTarget *t)
{
    return t && t->lat_e5 >= -9000000 && t->lat_e5 <= 9000000 && t->lon_e5 >= -18000000 &&
           t->lon_e5 <= 18000000;
}

/**
 * @brief 将目标经纬度编码为 SET_TARGET 载荷
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param t 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_target(RobotFrame *f, uint16_t seq, const RobotTarget *t)
{
    if (!robot_target_valid(t) || !InitializeFrameHeader(f, ROBOT_SET_TARGET, seq, 8))
    {
        return 0;
    }
    WriteLeU32(f->payload, (uint32_t)t->lat_e5);
    WriteLeU32(f->payload + 4, (uint32_t)t->lon_e5);
    return 1;
}

/**
 * @brief 校验并解码目标点载荷
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param t 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_target(const RobotFrame *f, RobotTarget *t)
{
    if (!f || !t || f->command != ROBOT_SET_TARGET || f->length != 8)
    {
        return 0;
    }
    t->lat_e5 = ReadLeI32(f->payload);
    t->lon_e5 = ReadLeI32(f->payload + 4);
    return robot_target_valid(t);
}

/**
 * @brief 构造启动、停止、查询或心跳请求，停止请求携带原因
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param cmd 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param reason 停止或拒绝原因码
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_request(RobotFrame *f, uint8_t cmd, uint16_t seq, uint8_t reason)
{
    if (cmd != ROBOT_START && cmd != ROBOT_STOP && cmd != ROBOT_QUERY && cmd != ROBOT_HEARTBEAT)
    {
        return 0;
    }
    if (cmd == ROBOT_STOP && (reason < ROBOT_STOP_USER || reason > ROBOT_STOP_FAULT))
    {
        return 0;
    }
    if (!InitializeFrameHeader(f, cmd, seq, (uint8_t)(cmd == ROBOT_STOP ? 1 : 0)))
    {
        return 0;
    }
    if (cmd == ROBOT_STOP)
    {
        f->payload[0] = reason;
    }
    return 1;
}

/**
 * @brief 校验请求命令与长度，并取出停止原因
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param reason 停止或拒绝原因码
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_request(const RobotFrame *f, uint8_t *reason)
{
    if (!f || !reason)
    {
        return 0;
    }
    *reason = 0;
    if (f->command == ROBOT_STOP && f->length == 1 && f->payload[0] >= ROBOT_STOP_USER &&
        f->payload[0] <= ROBOT_STOP_FAULT)
    {
        *reason = f->payload[0];
        return 1;
    }
    return f->length == 0 &&
           (f->command == ROBOT_START || f->command == ROBOT_QUERY || f->command == ROBOT_HEARTBEAT);
}

/**
 * @brief 校验并编码 MCU 动作应答
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param a 动作应答对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_ack(RobotFrame *f, uint16_t seq, const RobotAck *a)
{
    if (!a || a->command < ROBOT_SET_TARGET || a->command > ROBOT_STOP || a->accepted > 1 ||
        a->reason > ROBOT_REASON_BAD_PAYLOAD || a->stage > ROBOT_TEACHING ||
        !InitializeFrameHeader(f, ROBOT_ACK, seq, 4))
    {
        return 0;
    }
    f->payload[0] = a->command;
    f->payload[1] = a->accepted;
    f->payload[2] = a->reason;
    f->payload[3] = a->stage;
    return 1;
}

/**
 * @brief 校验并解码 MCU 动作应答
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param a 动作应答对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_ack(const RobotFrame *f, RobotAck *a)
{
    if (!f || !a || f->command != ROBOT_ACK || f->length != 4)
    {
        return 0;
    }
    a->command = f->payload[0];
    a->accepted = f->payload[1];
    a->reason = f->payload[2];
    a->stage = f->payload[3];
    return a->command >= ROBOT_SET_TARGET && a->command <= ROBOT_STOP && a->accepted <= 1 &&
           a->reason <= ROBOT_REASON_BAD_PAYLOAD && a->stage <= ROBOT_TEACHING;
}

/**
 * @brief 判断命令是否使用公共状态快照载荷
 * @param c 待判断的协议命令字
 * @return 计算结果或当前状态值。
 */
static int IsStatusCommand(uint8_t c)
{
    return c >= ROBOT_STATUS && c <= ROBOT_HEARTBEAT_ACK;
}

/**
 * @brief 检查状态码、标志位、启动标识及目标点范围
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 计算结果或当前状态值。
 */
static int IsStatusPayloadValid(const RobotStatus *s)
{
    RobotTarget t;
    if (!s || !s->boot_id || s->stage > ROBOT_TEACHING || s->fault > ROBOT_FAULT_INTERNAL ||
        s->outcome > ROBOT_FAILED || (s->ready_mask & ~ROBOT_READY_ALL) || (s->flags & ~7u))
    {
        return 0;
    }
    t.lat_e5 = s->lat_e5;
    t.lon_e5 = s->lon_e5;
    return !(s->ready_mask & ROBOT_READY_TARGET) || robot_target_valid(&t);
}

/**
 * @brief 将状态快照按显式字段偏移编码为 22 字节载荷
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param cmd 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_status(RobotFrame *f, uint8_t cmd, uint16_t seq, const RobotStatus *s)
{
    if (!IsStatusCommand(cmd) || !IsStatusPayloadValid(s) || !InitializeFrameHeader(f, cmd, seq, 22))
    {
        return 0;
    }
    WriteLeU32(f->payload, s->boot_id);
    f->payload[4] = s->stage;
    f->payload[5] = s->ready_mask;
    f->payload[6] = s->satellites;
    f->payload[7] = s->flags;
    WriteLeU16(f->payload + 8, s->distance_dm);
    WriteLeU16(f->payload + 10, s->visual_cm);
    f->payload[12] = s->fault;
    f->payload[13] = s->outcome;
    WriteLeU32(f->payload + 14, (uint32_t)s->lat_e5);
    WriteLeU32(f->payload + 18, (uint32_t)s->lon_e5);
    return 1;
}

/**
 * @brief 解码并校验 22 字节状态快照
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_status(const RobotFrame *f, RobotStatus *s)
{
    if (!f || !s || !IsStatusCommand(f->command) || f->length != 22)
    {
        return 0;
    }
    s->boot_id = ReadLeU32(f->payload);
    s->stage = f->payload[4];
    s->ready_mask = f->payload[5];
    s->satellites = f->payload[6];
    s->flags = f->payload[7];
    s->distance_dm = ReadLeU16(f->payload + 8);
    s->visual_cm = ReadLeU16(f->payload + 10);
    s->fault = f->payload[12];
    s->outcome = f->payload[13];
    s->lat_e5 = ReadLeI32(f->payload + 14);
    s->lon_e5 = ReadLeI32(f->payload + 18);
    return IsStatusPayloadValid(s);
}

/**
 * @brief 编码完整串口帧并追加 CRC，容量不足时不生成帧
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @param out 接收解析结果的输出对象
 * @param cap 输出缓冲区容量，单位字节
 * @return 完整帧字节数，参数无效或容量不足时返回零。
 */
size_t robot_frame_encode(const RobotFrame *f, uint8_t *out, size_t cap)
{
    size_t size;
    if (!f || !out || !f->seq || !f->session || f->length > ROBOT_PAYLOAD_MAX)
    {
        return 0;
    }
    size = (size_t)f->length + 13;
    if (cap < size)
    {
        return 0;
    }
    out[0] = 0xa5;
    out[1] = 0x5a;
    out[2] = ROBOT_PROTOCOL_VERSION;
    out[3] = f->command;
    out[4] = f->length;
    WriteLeU16(out + 5, f->seq);
    WriteLeU32(out + 7, f->session);
    memcpy(out + 11, f->payload, f->length);
    WriteLeU16(out + 11 + f->length, robot_crc16(out + 2, 9 + f->length));
    return size;
}

/**
 * @brief 清空流式解析器的待接收字节计数
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @return 无返回值。
 */
void robot_parser_init(RobotParser *p)
{
    if (p)
    {
        p->size = 0;
    }
}

/**
 * @brief 移除已消费字节或错误前缀，为下一次同步保留剩余数据
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @param n 本次处理的字节数量
 * @return 无返回值。
 */
static void DiscardParserPrefix(RobotParser *p, size_t n)
{
    memmove(p->bytes, p->bytes + n, p->size - n);
    p->size -= n;
}

/**
 * @brief 输入一个字节并搜索有效帧，校验失败时滑动重新同步
 * @param p 字节缓冲区或解析器对象，调用方保证所需容量
 * @param b 本次输入的单个字节
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @return 返回 1 表示获得完整合法帧，返回 0 表示继续收包或跳过无效输入。
 */
int robot_parser_feed(RobotParser *p, uint8_t b, RobotFrame *f)
{
    size_t total;
    if (!p || !f)
    {
        return 0;
    }
    if (p->size >= ROBOT_FRAME_MAX)
    {
        DiscardParserPrefix(p, 1);
    }
    p->bytes[p->size++] = b;
    while (p->size >= 2)
    {
        if (p->bytes[0] != 0xa5 || p->bytes[1] != 0x5a)
        {
            DiscardParserPrefix(p, 1);
            continue;
        }
        if (p->size < 5)
        {
            return 0;
        }
        if (p->bytes[2] != ROBOT_PROTOCOL_VERSION || p->bytes[4] > ROBOT_PAYLOAD_MAX)
        {
            DiscardParserPrefix(p, 1);
            continue;
        }
        total = (size_t)p->bytes[4] + 13;
        if (p->size < total)
        {
            return 0;
        }
        if (!ReadLeU16(p->bytes + 5) || !ReadLeU32(p->bytes + 7) ||
            ReadLeU16(p->bytes + total - 2) != robot_crc16(p->bytes + 2, total - 4))
        {
            DiscardParserPrefix(p, 1);
            continue;
        }
        f->command = p->bytes[3];
        f->length = p->bytes[4];
        f->seq = ReadLeU16(p->bytes + 5);
        f->session = ReadLeU32(p->bytes + 7);
        memset(f->payload, 0, sizeof(f->payload));
        memcpy(f->payload, p->bytes + 11, f->length);
        DiscardParserPrefix(p, total);
        return 1;
    }
    return 0;
}
