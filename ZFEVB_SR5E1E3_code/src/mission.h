#ifndef ROBOT_MISSION_H
#define ROBOT_MISSION_H
#include "protocol.h"

/* 单位均为毫秒，停稳样本数和历史命令数除外。 */
#define MISSION_HEARTBEAT_TIMEOUT_MS 1500u
#define MISSION_GNSS_TIMEOUT_MS 3000u
#define MISSION_GNSS_PAUSE_TIMEOUT_MS 3000u
#define MISSION_STOP_TIMEOUT_MS 2000u
#define MISSION_STOP_STABLE_MS 100u
#define MISSION_STOP_STABLE_SAMPLES 5u
#define MISSION_COMMAND_HISTORY_SIZE 8u
#define MISSION_VERIFY_FRAME_TIMEOUT_MS 5000u
#define MISSION_TRACK_FRAME_TIMEOUT_MS 1000u
#define MISSION_RESULT_INTERVAL_MS 1000u
#define MISSION_LED_DURATION_MS 3000u
#define MISSION_STOP_SAMPLE_MAX_GAP_MS 100u

/**
 * @brief 由 10 ms 定时中断推进任务模块时钟
 * @return 无返回值。
 */
void Mission_Clock10ms(void);
/**
 * @brief 读取任务时钟毫秒值，调用方以无符号差值处理回绕
 * @return 32 位毫秒计数，可能回绕，使用无符号差值比较期限。
 */
uint32_t Mission_NowMs(void);
/**
 * @brief 在首次上电时记录启动标识与硬件健康状态，并清零底盘输出
 * @param boot_id 本次上电非零标识，样机实现存在碰撞可能
 * @param hardware_ok 初始化阶段的硬件健康结果，非零表示成功
 * @return 无返回值。本入口仅用于上电初始化，不提供运行期任务复位。
 */
void Mission_Init(uint32_t boot_id, int hardware_ok);
/**
 * @brief 处理会话切换、请求去重和目标、启动、停止命令
 * @param frame 输入帧或待填充的帧对象，调用方持有存储
 * @return 无返回值。
 */
void Mission_HandleFrame(const RobotFrame *frame);
/**
 * @brief 在控制计算前处理按键、链路保护及定位短暂波动暂停
 * @return 无返回值。
 */
void Mission_BeforeControl(void);
/**
 * @brief 在控制输出后判断停稳、视觉核验与终态，并发送阶段变化
 * @return 无返回值。
 */
void Mission_AfterControl(void);
/**
 * @brief 成功解析 GNSS 数据后更新新鲜度时间戳
 * @param valid_parse 本次 GNSS 解析是否成功
 * @return 无返回值。
 */
void Mission_RecordGnss(int valid_parse);
/**
 * @brief 记录视觉阶段起点并隔离本次任务之前的旧视觉帧
 * @return 无返回值。
 */
void Mission_EnterVision(void);
/**
 * @brief 检查任务运行条件及定位暂停标志，决定是否允许运动
 * @return 计算结果或当前状态值。
 */
int Mission_MotionAllowed(void);
/**
 * @brief 综合任务状态与视觉停车要求决定是否强制零输出
 * @return 计算结果或当前状态值。
 */
int Mission_ForceZeroOutput(void);
/**
 * @brief 读取编码器与 PWM 联合判定的停稳标志
 * @return 计算结果或当前状态值。
 */
int Mission_IsStopped(void);
/**
 * @brief 读取本次上电实验是否已经锁存结束结果
 * @return 计算结果或当前状态值。
 */
int Mission_IsTerminal(void);
/**
 * @brief 累计有效轮速及零输出样本，确认连续停稳时间
 * @param sensors_valid 本次轮速及输出采样是否有效
 * @return 无返回值。
 */
void Mission_ObserveChassis(int sensors_valid);
/**
 * @brief 关闭导航与视觉驱动并清零输出，等待实际停稳后结束任务
 * @param reason 停止或拒绝原因码
 * @param fault 故障码，零表示没有附加故障
 * @return 无返回值。
 */
void Robot_Emergency_Stop(uint8_t reason, uint8_t fault);

/* 以下入口仍由原有硬件/算法模块实现。 */
/**
 * @brief 清零目标轮速、控制器历史状态与底盘硬件输出
 * @return 无返回值。
 */
void Chassis_ResetOutput(void);
/**
 * @brief 校验远程导航条件并初始化本次航向控制状态
 * @return 计算结果或当前状态值。
 */
int Navigation_StartRemote(void);
/**
 * @brief 用当前坐标和目标点重新计算距离、方位与航向误差
 * @return 无返回值。
 */
void Sensors_UpdateNavigation(void);
/**
 * @brief 原子取走本地停止按键事件，同时清理未使用的按键单击
 * @return 计算结果或当前状态值。
 */
int Board_TakeStopClick(void);

/**
 * @brief 原子复制中断发布的完整视觉数据供主循环使用
 * @return 无返回值。
 */
void Vision_UpdateSnapshot(void);
/**
 * @brief 记录本次视觉任务的帧序号起点，隔离旧数据
 * @return 无返回值。
 */
void Vision_BeginMission(void);
/**
 * @brief 检查视觉帧是否属于本次任务且未超过指定有效期
 * @param max_age_ms 可接受的最大帧年龄，单位毫秒
 * @return 计算结果或当前状态值。
 */
int Vision_IsFresh(uint32_t max_age_ms);
/**
 * @brief 返回当前视觉快照的年龄，无有效快照时返回失效年龄
 * @return 计算结果或当前状态值。
 */
uint32_t Vision_AgeMs(void);
/**
 * @brief 汇总目标、定位、停稳及终态标志为协议状态快照
 * @param status MCU 状态快照
 * @return 无返回值。
 */
void Mission_BuildStatus(RobotStatus *status);
#endif
