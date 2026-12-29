#ifndef ROBOT_PROTOCOL_H
#define ROBOT_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C"
{
#endif

/* 线上所有多字节数值为小端。类型仅在本机使用，禁止直接发送结构体。 */
#define ROBOT_PROTOCOL_VERSION 1u
#define ROBOT_PAYLOAD_MAX 32u
#define ROBOT_FRAME_MAX 45u
#define ROBOT_DISTANCE_INVALID UINT16_MAX
#define ROBOT_DISTANCE_MAX 65534u

typedef enum
{
    ROBOT_SET_TARGET = 0x01,
    ROBOT_START = 0x02,
    ROBOT_STOP = 0x03,
    ROBOT_QUERY = 0x04,
    ROBOT_HEARTBEAT = 0x05,
    ROBOT_ACK = 0x81,
    ROBOT_STATUS = 0x82,
    ROBOT_STAGE_EVENT = 0x83,
    ROBOT_RESULT = 0x84,
    ROBOT_HEARTBEAT_ACK = 0x85
} RobotCommand;

typedef enum
{
    ROBOT_IDLE = 0,
    ROBOT_NAVIGATION = 1,
    ROBOT_VISUAL_SEARCH = 2,
    ROBOT_VISUAL_APPROACH = 3,
    ROBOT_PARKING = 4,
    ROBOT_VERIFYING = 5,
    ROBOT_COMPLETED = 6,
    ROBOT_STOPPING = 7,
    ROBOT_FAULT = 8,
    ROBOT_TEACHING = 9
} RobotStage;

typedef enum
{
    ROBOT_FAULT_NONE = 0,
    ROBOT_FAULT_GNSS = 1,
    ROBOT_FAULT_VISION = 2,
    ROBOT_FAULT_STALL = 3,
    ROBOT_FAULT_ENCODER = 4,
    ROBOT_FAULT_LINK = 5,
    ROBOT_FAULT_STOP_TIMEOUT = 6,
    ROBOT_FAULT_INTERNAL = 7
} RobotFault;

typedef enum
{
    ROBOT_OUTCOME_NONE = 0,
    ROBOT_SUCCESS = 1,
    ROBOT_CANCELLED = 2,
    ROBOT_FAILED = 3
} RobotOutcome;

typedef enum
{
    ROBOT_REASON_OK = 0,
    ROBOT_REASON_BUSY = 1,
    ROBOT_REASON_NOT_READY = 2,
    ROBOT_REASON_BAD_COORDINATE = 3,
    ROBOT_REASON_BAD_STATE = 4,
    ROBOT_REASON_DONE = 5,
    ROBOT_REASON_CONFLICT = 6,
    ROBOT_REASON_BAD_PAYLOAD = 7
} RobotReason;

typedef enum
{
    ROBOT_STOP_USER = 1,
    ROBOT_STOP_PC_LOST = 2,
    ROBOT_STOP_GATEWAY_EXIT = 3,
    ROBOT_STOP_LINK_LOST = 4,
    ROBOT_STOP_FAULT = 5
} RobotStopReason;

enum
{
    ROBOT_READY_TARGET = 1u << 0,
    ROBOT_READY_GNSS = 1u << 1,
    ROBOT_READY_SATELLITES = 1u << 2,
    ROBOT_READY_STOPPED = 1u << 3,
    ROBOT_READY_NO_FAULT = 1u << 4,
    ROBOT_READY_ALL = 0x1f
};

enum
{
    ROBOT_FLAG_STOPPED = 1u << 0,
    ROBOT_FLAG_LED_EXECUTED = 1u << 1,
    ROBOT_FLAG_TERMINAL = 1u << 2
};

typedef struct
{
    int32_t lat_e5, lon_e5;
} RobotTarget;

typedef struct
{
    uint8_t command, accepted, reason, stage;
} RobotAck;

/* STATUS/STAGE_EVENT/RESULT/HEARTBEAT_ACK 共用 22 字节状态快照。 */
typedef struct
{
    uint32_t boot_id; /* MCU 启动标识非零；当前样机混洗实现仍有碰撞可能，详见 MCU 接入说明。 */
    uint8_t stage, ready_mask, satellites, flags;
    uint16_t distance_dm, visual_cm;
    uint8_t fault, outcome;
    int32_t lat_e5, lon_e5;
} RobotStatus;

typedef struct
{
    uint8_t command, length;
    uint32_t session; /* 打包载荷后设置，必须非零。应答回显请求会话。 */
    uint16_t seq;     /* 请求应答回显，主动事件使用 MCU 自己的递增序号。 */
    uint8_t payload[ROBOT_PAYLOAD_MAX];
} RobotFrame;

typedef struct
{
    uint8_t bytes[ROBOT_FRAME_MAX];
    size_t size;
} RobotParser;

/**
 * @brief 按 CRC-16/IBM-3740 参数计算帧校验值
 * @param data 输入字节缓冲区
 * @param size 有效字节数
 * @return 计算结果或当前状态值。
 */
uint16_t robot_crc16(const uint8_t *data, size_t size);
/**
 * @brief 检查 e5 定点经纬度是否处于合法地理范围
 * @param target 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_target_valid(const RobotTarget *target);
/**
 * @brief 将目标经纬度编码为 SET_TARGET 载荷
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param target 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_target(RobotFrame *frame, uint16_t seq, const RobotTarget *target);
/**
 * @brief 校验并解码目标点载荷
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param target 定点经纬度对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_target(const RobotFrame *frame, RobotTarget *target);
/**
 * @brief 构造启动、停止、查询或心跳请求，停止请求携带原因
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param command 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param stop_reason 停止原因码
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_request(RobotFrame *frame, uint8_t command, uint16_t seq, uint8_t stop_reason);
/**
 * @brief 校验请求命令与长度，并取出停止原因
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param stop_reason 停止原因码
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_request(const RobotFrame *frame, uint8_t *stop_reason);
/**
 * @brief 校验并编码 MCU 动作应答
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param ack 动作应答对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_ack(RobotFrame *frame, uint16_t seq, const RobotAck *ack);
/**
 * @brief 校验并解码 MCU 动作应答
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param ack 动作应答对象
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_ack(const RobotFrame *frame, RobotAck *ack);
/**
 * @brief 将状态快照按显式字段偏移编码为 22 字节载荷
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param command 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @param status MCU 状态快照
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_pack_status(RobotFrame *frame, uint8_t command, uint16_t seq, const RobotStatus *status);
/**
 * @brief 解码并校验 22 字节状态快照
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param status MCU 状态快照
 * @return 真或非零表示成功或条件成立，假或零表示失败或条件不成立。
 */
int robot_unpack_status(const RobotFrame *frame, RobotStatus *status);
/**
 * @brief 编码完整串口帧并追加 CRC，容量不足时不生成帧
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @param output 接收编码结果的输出缓冲区
 * @param capacity 输出缓冲区容量，单位字节
 * @return 完整帧字节数，参数无效或容量不足时返回零。
 */
size_t robot_frame_encode(const RobotFrame *frame, uint8_t *output, size_t capacity);
/**
 * @brief 清空流式解析器的待接收字节计数
 * @param parser 调用方持有的流式解析器实例
 * @return 无返回值。
 */
void robot_parser_init(RobotParser *parser);
/* 逐字节输入。返回 1 表示得到完整且 CRC 正确的帧，0 表示继续收包。 */
/**
 * @brief 输入一个字节并搜索有效帧，校验失败时滑动重新同步
 * @param parser 调用方持有的流式解析器实例
 * @param byte 本次输入的单个字节
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @return 返回 1 表示获得完整合法帧，返回 0 表示继续收包或跳过无效输入。
 */
int robot_parser_feed(RobotParser *parser, uint8_t byte, RobotFrame *frame);
#ifdef __cplusplus
}
#endif
#endif
