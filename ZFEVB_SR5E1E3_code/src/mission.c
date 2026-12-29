#include "robot.h"
#include "mission.h"
#include "linux_uart.h"
#include <math.h>
#include <string.h>

static volatile uint32_t clock_ticks;
static uint32_t boot_identifier, session, heartbeat_time, gnss_time;
static uint16_t heartbeat_seq, action_highwater, event_sequence;
static uint8_t heartbeat_seen, gnss_seen, hardware_healthy;
static uint8_t active, stopping, terminal, stopped, fault_code, stage;
static uint8_t outcome, pending_outcome, led_executed, verify_seen;
static uint8_t stable_samples;
static uint32_t stop_start, stable_start, sample_time, vision_start, led_start, result_time;
static RobotTarget target;
static RobotStatus last_event;
static uint8_t have_event;
static uint8_t navigation_paused;
static uint32_t navigation_pause_start;

typedef struct
{
    RobotFrame request;
    RobotAck ack;
    uint8_t used;
} CommandRecord;

static CommandRecord history[MISSION_COMMAND_HISTORY_SIZE];
static unsigned history_next;

/**
 * @brief 由 10 ms 定时中断推进任务模块时钟
 * @return 无返回值。
 */
void Mission_Clock10ms(void)
{
    ++clock_ticks;
}

/**
 * @brief 读取任务时钟毫秒值，调用方以无符号差值处理回绕
 * @return 32 位毫秒计数，可能回绕，使用无符号差值比较期限。
 */
uint32_t Mission_NowMs(void)
{
    return clock_ticks * 10u;
}

/**
 * @brief 读取编码器与 PWM 联合判定的停稳标志
 * @return 计算结果或当前状态值。
 */
int Mission_IsStopped(void)
{
    return stopped != 0;
}

/**
 * @brief 读取本次上电实验是否已经锁存结束结果
 * @return 计算结果或当前状态值。
 */
int Mission_IsTerminal(void)
{
    return terminal != 0;
}

/**
 * @brief 在首次上电时记录启动标识与硬件健康状态，并清零底盘输出
 * @param boot_id 本次上电非零标识，样机实现存在碰撞可能
 * @param hardware_ok 初始化阶段的硬件健康结果，非零表示成功
 * @return 无返回值。本入口仅用于上电初始化，不提供运行期任务复位。
 */
void Mission_Init(uint32_t boot_id, int hardware_ok)
{
    boot_identifier = boot_id ? boot_id : 1u;
    hardware_healthy = hardware_ok != 0;
    fault_code = hardware_healthy ? ROBOT_FAULT_NONE : ROBOT_FAULT_INTERNAL;
    stage = hardware_healthy ? ROBOT_IDLE : ROBOT_FAULT;
    sample_time = Mission_NowMs();
    Chassis_ResetOutput();
}

/**
 * @brief 成功解析 GNSS 数据后更新新鲜度时间戳
 * @param valid_parse 本次 GNSS 解析是否成功
 * @return 无返回值。
 */
void Mission_RecordGnss(int valid_parse)
{
    if (valid_parse)
    {
        gnss_seen = 1;
        gnss_time = Mission_NowMs();
    }
}

/**
 * @brief 检查 GNSS 数据是否新鲜、定位有效且坐标为有限数值
 * @return 计算结果或当前状态值。
 */
static int IsGnssFixFreshAndValid(void)
{
    return gnss_seen && (uint32_t)(Mission_NowMs() - gnss_time) < MISSION_GNSS_TIMEOUT_MS &&
           gnss_info.state == 1 && isfinite(gnss_info.latitude) && isfinite(gnss_info.longitude);
}

/**
 * @brief 检查任务运行条件及定位暂停标志，决定是否允许运动
 * @return 计算结果或当前状态值。
 */
int Mission_MotionAllowed(void)
{
    return active && !stopping && !terminal && !fault_code && !navigation_paused;
}

/**
 * @brief 综合任务状态与视觉停车要求决定是否强制零输出
 * @return 计算结果或当前状态值。
 */
int Mission_ForceZeroOutput(void)
{
    return !Mission_MotionAllowed() || (ptz_auto_mode && (!Vision_IsFresh(MISSION_VERIFY_FRAME_TIMEOUT_MS) ||
                                                          vision_type == 2 || vision_type == 4));
}

/**
 * @brief 累计有效轮速及零输出样本，确认连续停稳时间
 * @param sensors_valid 本次轮速及输出采样是否有效
 * @return 无返回值。
 */
void Mission_ObserveChassis(int sensors_valid)
{
    const uint32_t now = Mission_NowMs();
    /* 输出必须已经写为 0，目标也为 0，再累计连续有效轮速样本。 */
    const int quiet = sensors_valid && left_target_cmd == 0 && right_target_cmd == 0 && left_pwm == 0 &&
                      right_pwm == 0 && left_pulse >= -1 && left_pulse <= 1 && right_pulse >= -1 &&
                      right_pulse <= 1 && (uint32_t)(now - sample_time) <= MISSION_STOP_SAMPLE_MAX_GAP_MS;
    sample_time = now;
    if (!quiet)
    {
        stable_samples = 0;
        stopped = 0;
        return;
    }
    if (!stable_samples)
    {
        stable_start = now;
    }
    if (stable_samples < MISSION_STOP_STABLE_SAMPLES)
    {
        ++stable_samples;
    }
    stopped = stable_samples >= MISSION_STOP_STABLE_SAMPLES &&
              (uint32_t)(now - stable_start) >= MISSION_STOP_STABLE_MS;
}

/**
 * @brief 关闭导航与视觉驱动并清零输出，等待实际停稳后结束任务
 * @param reason 停止或拒绝原因码
 * @param fault 故障码，零表示没有附加故障
 * @return 无返回值。
 */
void Robot_Emergency_Stop(uint8_t reason, uint8_t fault)
{
    if (terminal)
    {
        Chassis_ResetOutput();
        return;
    }
    if (!stopping)
    {
        stop_start = Mission_NowMs();
        stable_samples = 0;
        stopped = 0;
        pending_outcome = reason == ROBOT_STOP_USER && !fault ? ROBOT_CANCELLED : ROBOT_FAILED;
    }
    if (fault && !fault_code)
    {
        fault_code = fault;
    }
    if (fault_code)
    {
        pending_outcome = ROBOT_FAILED;
    }
    stopping = 1;
    navigation_paused = 0;
    stage = ROBOT_STOPPING;
    current_state = STATE_IDLE;
    ptz_auto_mode = 0;
    gps_arrived_flag = 0;
    left_target_cmd = right_target_cmd = 0;
    target_yaw = yaw_angle;
    Chassis_ResetOutput();
    sprintf(ui_prompt, "%-20s", fault_code ? "FAULT: STOPPING" : "Stopping...");
}

/**
 * @brief 记录视觉阶段起点并隔离本次任务之前的旧视觉帧
 * @return 无返回值。
 */
void Mission_EnterVision(void)
{
    if (!Mission_MotionAllowed())
    {
        return;
    }
    ptz_auto_mode = 1;
    gps_arrived_flag = 0;
    vision_start = Mission_NowMs();
    verify_seen = 0;
    Vision_BeginMission();
    stage = ROBOT_VISUAL_SEARCH;
}

/**
 * @brief 缩放距离并检查范围，异常值返回协议无效距离标记
 * @param value 待缩放距离或输入配置值
 * @param scale 距离换算比例
 * @return 换算后的距离，不能表示时返回 ROBOT_DISTANCE_INVALID。
 */
static uint16_t ScaleDistanceToU16(double value, double scale)
{
    const double v = value * scale;
    if (!isfinite(v) || v < 0 || v > ROBOT_DISTANCE_MAX)
    {
        return ROBOT_DISTANCE_INVALID;
    }
    return (uint16_t)(v + 0.5);
}

/**
 * @brief 汇总目标、定位、停稳及终态标志为协议状态快照
 * @param s 文本或状态对象，数据含义由函数作用说明
 * @return 无返回值。
 */
void Mission_BuildStatus(RobotStatus *s)
{
    memset(s, 0, sizeof(*s));
    s->boot_id = boot_identifier;
    s->stage = stage;
    if (has_target)
    {
        s->ready_mask |= ROBOT_READY_TARGET;
    }
    if (IsGnssFixFreshAndValid())
    {
        s->ready_mask |= ROBOT_READY_GNSS;
    }
    if (IsGnssFixFreshAndValid() && gnss_info.satellite_used > 4)
    {
        s->ready_mask |= ROBOT_READY_SATELLITES;
    }
    if (stopped)
    {
        s->ready_mask |= ROBOT_READY_STOPPED;
        s->flags |= ROBOT_FLAG_STOPPED;
    }
    if (!fault_code && hardware_healthy)
    {
        s->ready_mask |= ROBOT_READY_NO_FAULT;
    }
    if (terminal)
    {
        s->flags |= ROBOT_FLAG_TERMINAL;
    }
    if (led_executed)
    {
        s->flags |= ROBOT_FLAG_LED_EXECUTED;
    }
    s->satellites = gnss_info.satellite_used;
    s->distance_dm = stage == ROBOT_NAVIGATION && IsGnssFixFreshAndValid()
                         ? ScaleDistanceToU16(nav_distance, 10.0)
                         : ROBOT_DISTANCE_INVALID;
    s->visual_cm = ptz_auto_mode && Vision_IsFresh(MISSION_VERIFY_FRAME_TIMEOUT_MS) && vision_distance
                       ? vision_distance
                       : ROBOT_DISTANCE_INVALID;
    s->fault = fault_code;
    s->outcome = outcome;
    s->lat_e5 = target.lat_e5;
    s->lon_e5 = target.lon_e5;
}

/**
 * @brief 构造指定类型状态帧，回显当前会话并排队发送
 * @param command 协议命令字
 * @param seq 请求或事件序号，必须符合当前会话的序号约定
 * @return 无返回值。
 */
static void SendStatusSnapshot(uint8_t command, uint16_t seq)
{
    RobotFrame f;
    RobotStatus s;
    Mission_BuildStatus(&s);
    if (!seq || !session || !robot_pack_status(&f, command, seq, &s))
    {
        return;
    }
    f.session = session;
    (void)LinuxUart_Send(&f);
}

/**
 * @brief 按原请求会话及序号发送动作应答
 * @param request 原请求帧，用于回显会话号与请求序号
 * @param ack 动作应答对象
 * @return 无返回值。
 */
static void SendCommandAcknowledgement(const RobotFrame *request, const RobotAck *ack)
{
    RobotFrame f;
    if (!robot_pack_ack(&f, request->seq, ack))
    {
        return;
    }
    f.session = request->session;
    (void)LinuxUart_Send(&f);
}

/**
 * @brief 处理会话切换、请求去重和目标、启动、停止命令
 * @param f 协议帧对象，输入或输出方向由编解码操作决定
 * @return 无返回值。
 */
void Mission_HandleFrame(const RobotFrame *f)
{
    uint8_t reason = 0;
    unsigned i;
    if (f->session != session)
    {
        if (f->command != ROBOT_QUERY || !robot_unpack_request(f, &reason))
        {
            return;
        }
        if (active || stopping)
        {
            Robot_Emergency_Stop(ROBOT_STOP_LINK_LOST, ROBOT_FAULT_LINK);
        }
        session = f->session;
        heartbeat_seen = 0;
        heartbeat_seq = 0;
        action_highwater = 0;
        event_sequence = 0;
        have_event = 0;
        memset(history, 0, sizeof(history));
        history_next = 0;
    }
    if (f->command == ROBOT_QUERY || f->command == ROBOT_HEARTBEAT)
    {
        if (!robot_unpack_request(f, &reason))
        {
            return;
        }
        if (f->command == ROBOT_HEARTBEAT)
        {
            if (f->seq > heartbeat_seq)
            {
                heartbeat_seq = f->seq;
                heartbeat_time = Mission_NowMs();
                heartbeat_seen = 1;
            }
            SendStatusSnapshot(ROBOT_HEARTBEAT_ACK, f->seq);
        }
        else
        {
            SendStatusSnapshot(ROBOT_STATUS, f->seq);
        }
        return;
    }
    if (f->command != ROBOT_SET_TARGET && f->command != ROBOT_START && f->command != ROBOT_STOP)
    {
        return;
    }
    for (i = 0; i < MISSION_COMMAND_HISTORY_SIZE; ++i)
    {
        if (history[i].used && history[i].request.seq == f->seq)
        {
            RobotAck ack = history[i].ack;
            if (history[i].request.command != f->command || history[i].request.length != f->length ||
                memcmp(history[i].request.payload, f->payload, f->length) != 0)
            {
                ack.command = f->command;
                ack.accepted = 0;
                ack.reason = ROBOT_REASON_CONFLICT;
                ack.stage = stage;
            }
            SendCommandAcknowledgement(f, &ack);
            return;
        }
    }
    {
        RobotAck ack = {f->command, 0, ROBOT_REASON_OK, stage};
        RobotStatus s;
        RobotTarget incoming;
        Mission_BuildStatus(&s);
        if (f->seq <= action_highwater && f->command != ROBOT_STOP)
        {
            ack.reason = ROBOT_REASON_CONFLICT;
        }
        else if (f->command == ROBOT_STOP)
        {
            if (!robot_unpack_request(f, &reason))
            {
                ack.reason = ROBOT_REASON_BAD_PAYLOAD;
            }
            else
            {
                if (!terminal)
                {
                    Robot_Emergency_Stop(
                        reason, reason == ROBOT_STOP_USER
                                    ? 0
                                    : (reason == ROBOT_STOP_FAULT ? ROBOT_FAULT_INTERNAL : ROBOT_FAULT_LINK));
                }
                ack.accepted = 1;
            }
        }
        else if (terminal || stopping)
        {
            ack.reason = ROBOT_REASON_DONE;
        }
        else if (active)
        {
            ack.reason = ROBOT_REASON_BUSY;
        }
        else if (f->command == ROBOT_SET_TARGET)
        {
            if (!robot_unpack_target(f, &incoming))
            {
                ack.reason = ROBOT_REASON_BAD_COORDINATE;
            }
            else if (!stopped || fault_code)
            {
                ack.reason = ROBOT_REASON_BAD_STATE;
            }
            else
            {
                target = incoming;
                target_lat = target.lat_e5 / 100000.0;
                target_lon = target.lon_e5 / 100000.0;
                has_target = 1;
                Sensors_UpdateNavigation();
                ack.accepted = 1;
            }
        }
        else if (!robot_unpack_request(f, &reason))
        {
            ack.reason = ROBOT_REASON_BAD_PAYLOAD;
        }
        else if (s.ready_mask != ROBOT_READY_ALL || !heartbeat_seen ||
                 (uint32_t)(Mission_NowMs() - heartbeat_time) >= MISSION_HEARTBEAT_TIMEOUT_MS)
        {
            ack.reason = ROBOT_REASON_NOT_READY;
        }
        else if (!Navigation_StartRemote())
        {
            ack.reason = ROBOT_REASON_NOT_READY;
        }
        else
        {
            active = 1;
            stage = ROBOT_NAVIGATION;
            stopped = 0;
            stable_samples = 0;
            verify_seen = 0;
            ack.accepted = 1;
        }
        ack.stage = stage;
        if (f->seq > action_highwater)
        {
            action_highwater = f->seq;
        }
        history[history_next].used = 1;
        history[history_next].request = *f;
        history[history_next].ack = ack;
        history_next = (history_next + 1u) % MISSION_COMMAND_HISTORY_SIZE;
        SendCommandAcknowledgement(f, &ack);
    }
}

/**
 * @brief 在控制计算前处理按键、链路保护及定位短暂波动暂停
 * @return 无返回值。
 */
void Mission_BeforeControl(void)
{
    const int local_stop = Board_TakeStopClick();
    const int uart_error = LinuxUart_TakeError();
    /* 待机可重新收帧，不把本地误按或一次传输错误消费成单次任务终态。
       远程 STOP 的语义仍由 Mission_HandleFrame 决定。 */
    if (active || stopping)
    {
        if (local_stop)
        {
            Robot_Emergency_Stop(ROBOT_STOP_USER, 0);
        }
        if (uart_error)
        {
            Robot_Emergency_Stop(ROBOT_STOP_LINK_LOST, ROBOT_FAULT_LINK);
        }
    }
    if (!active || stopping || terminal)
    {
        return;
    }
    if (!heartbeat_seen || (uint32_t)(Mission_NowMs() - heartbeat_time) >= MISSION_HEARTBEAT_TIMEOUT_MS)
    {
        Robot_Emergency_Stop(ROBOT_STOP_LINK_LOST, ROBOT_FAULT_LINK);
    }
    else if (!ptz_auto_mode)
    {
        const uint32_t now = Mission_NowMs();
        /* 数据完全过期或数值异常直接失败，不在原有 3 秒新鲜度之外再追加等待。 */
        if (!gnss_seen || (uint32_t)(now - gnss_time) >= MISSION_GNSS_TIMEOUT_MS ||
            !isfinite(gnss_info.latitude) || !isfinite(gnss_info.longitude) || !isfinite(nav_distance) ||
            !isfinite(nav_yaw_error))
        {
            Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_GNSS);
            return;
        }
        if (!IsGnssFixFreshAndValid() || gnss_info.satellite_used <= 4)
        {
            if (!navigation_paused)
            {
                navigation_paused = 1;
                navigation_pause_start = now;
                sprintf(ui_prompt, "%-20s", "GNSS Pause...");
            }
            Chassis_ResetOutput();
            if ((uint32_t)(now - navigation_pause_start) >= MISSION_GNSS_PAUSE_TIMEOUT_MS)
            {
                Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_GNSS);
            }
            return;
        }
        if (navigation_paused)
        {
            navigation_paused = 0;
            sprintf(ui_prompt, "%-20s", "Navigating...");
        }
    }
    else if (ptz_auto_mode)
    {
        const uint32_t limit = verify_seen ? MISSION_VERIFY_FRAME_TIMEOUT_MS : MISSION_TRACK_FRAME_TIMEOUT_MS;
        if ((uint32_t)(Mission_NowMs() - vision_start) > limit && !Vision_IsFresh(limit))
        {
            Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_VISION);
        }
    }
}

/**
 * @brief 清零输出并锁存本次任务结果，成功时记录完成灯动作
 * @param result 需要锁存的任务结果码
 * @return 无返回值。
 */
static void LatchTerminalOutcome(uint8_t result)
{
    if (result == ROBOT_SUCCESS && zf_pwm_set_duty(PWM_TIM3_CH3_H0, 0) != ZF_NO_ERROR)
    {
        Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_INTERNAL);
        return;
    }
    active = 0;
    stopping = 0;
    terminal = 1;
    outcome = result;
    current_state = STATE_IDLE;
    ptz_auto_mode = 0;
    gps_arrived_flag = 0;
    Chassis_ResetOutput();
    if (result == ROBOT_SUCCESS)
    {
        stage = ROBOT_COMPLETED;
        led_executed = 1;
        led_start = Mission_NowMs();
        mission_completed = 1;
        sprintf(ui_prompt, "%-20s", "Mission Complete!");
    }
    else
    {
        stage = fault_code ? ROBOT_FAULT : ROBOT_IDLE;
    }
    result_time = Mission_NowMs() - MISSION_RESULT_INTERVAL_MS;
}

/**
 * @brief 在控制输出后判断停稳、视觉核验与终态，并发送阶段变化
 * @return 无返回值。
 */
void Mission_AfterControl(void)
{
    RobotStatus s;
    const uint32_t now = Mission_NowMs();
    if (terminal && led_executed && (uint32_t)(now - led_start) >= MISSION_LED_DURATION_MS)
    {
        zf_pwm_set_duty(PWM_TIM3_CH3_H0, PWM_DUTY_MAX); /* 灯灭不清历史完成位。 */
    }
    if (stopping)
    {
        if (stopped)
        {
            LatchTerminalOutcome(pending_outcome);
        }
        else if ((uint32_t)(now - stop_start) >= MISSION_STOP_TIMEOUT_MS)
        {
            if (!fault_code)
            {
                fault_code = ROBOT_FAULT_STOP_TIMEOUT;
            }
            pending_outcome = ROBOT_FAILED;
            stage = ROBOT_FAULT;
        }
    }
    else if (active && ptz_auto_mode && Vision_IsFresh(MISSION_VERIFY_FRAME_TIMEOUT_MS))
    {
        if (vision_type == 0)
        {
            stage = ROBOT_VISUAL_SEARCH;
        }
        else if (vision_type == 1)
        {
            stage = ROBOT_VISUAL_APPROACH;
        }
        else if (vision_type == 2)
        {
            verify_seen = 1;
            stage = stopped ? ROBOT_VERIFYING : ROBOT_PARKING;
        }
        else if (vision_type == 4)
        {
            if (!verify_seen)
            {
                Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_VISION);
            }
            else if (stopped)
            {
                LatchTerminalOutcome(ROBOT_SUCCESS);
            }
        }
        else
        {
            Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_VISION);
        }
    }
    if (!session)
    {
        return;
    }
    Mission_BuildStatus(&s);
    if (!have_event || s.stage != last_event.stage || s.ready_mask != last_event.ready_mask ||
        s.flags != last_event.flags || s.fault != last_event.fault || s.outcome != last_event.outcome)
    {
        if (event_sequence < UINT16_MAX)
        {
            SendStatusSnapshot(ROBOT_STAGE_EVENT, ++event_sequence);
        }
        last_event = s;
        have_event = 1;
    }
    if (terminal && (uint32_t)(now - result_time) >= MISSION_RESULT_INTERVAL_MS)
    {
        if (event_sequence < UINT16_MAX)
        {
            SendStatusSnapshot(ROBOT_RESULT, ++event_sequence);
        }
        result_time = now;
    }
}
