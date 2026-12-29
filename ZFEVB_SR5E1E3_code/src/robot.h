#ifndef DELIVERY_ROBOT_H
#define DELIVERY_ROBOT_H

// 竞赛固件的模块接口。先读 main.c，再从调用处跳转到对应实现。
#include "zf_libraries_headfile.h"
#include "zf_device_ips200.h"
#include "zf_device_gnss.h"
#include <stdio.h>
#include "mission.h"

// 只描述 GNSS 导航阶段。转入视觉时，导航可为 IDLE，但底盘仍可能运动。
typedef enum
{
    STATE_IDLE = 0,  // 导航待机，等待按键或由视觉控制
    STATE_TEACHING,  // 示教模式：允许手动推车或打点记录坐标
    STATE_NAVIGATING // 导航模式：闭环自动寻路
} SystemState;

// 主循环按声明顺序调用。两个回调由 board.c 注册，异步更新按键和视觉数据。
/**
 * @brief 按硬件依赖顺序初始化外设并建立任务及串口运行条件
 * @return 无返回值。
 */
void System_Init(void);
/**
 * @brief 采集 IMU、GNSS 和编码器数据，并上报硬件读取异常
 * @return 无返回值。
 */
void Sensor_Update(void);
/**
 * @brief 根据 GNSS 距离与航向误差生成底盘速度指令
 * @return 无返回值。
 */
void Navigation_Task(void);
/**
 * @brief 按视觉搜索、接近和停车阶段更新底盘与云台指令
 * @return 无返回值。
 */
void Vision_Track_Task(void);
/**
 * @brief 执行轮速闭环控制，并在保护要求下强制零输出
 * @return 无返回值。
 */
void Chassis_Task(void);
/**
 * @brief 将当前导航、视觉与任务信息刷新到本地屏幕
 * @return 无返回值。
 */
void UI_Update(void);
/**
 * @brief 由定时中断更新按键状态和任务时钟
 * @param event 驱动回调事件标识
 * @param ptr 驱动回调上下文
 * @return 无返回值。
 */
void pit_handler_10ms(uint32 event, void *ptr);
/**
 * @brief 在视觉串口中断中组帧并发布校验通过的数据快照
 * @param event 驱动回调事件标识
 * @param ptr 驱动回调上下文
 * @return 无返回值。
 */
void uart2_rx_callback(uint32 event, void *ptr);
/**
 * @brief 初始化云台 PWM 并设置初始角度
 * @return 无返回值。
 */
void PTZ_Init(void);
/**
 * @brief 限制云台目标角度并更新对应舵机 PWM
 * @param pan_deg 水平目标角度，单位度
 * @param tilt_deg 俯仰目标角度，单位度
 * @return 无返回值。
 */
void PTZ_Set_Angle(float pan_deg, float tilt_deg);

// 各变量的定义在下列文件中。这里只声明跨文件需要的量。
// board.c → 导航、视觉
extern volatile uint8 key_c7_click, key_c8_click, key_c9_click, key_c10_hold;

// sensors.c → 导航、底盘和显示。初始化时由 board.c 写入零偏和计数基准。
extern float gyro_z_offset, yaw_angle;
extern uint32 last_cycles;
extern int16 left_pulse, right_pulse;
extern double nav_distance, nav_yaw_error;

// navigation.c → 传感器解算、视觉和显示
extern SystemState current_state;
extern uint8 has_target, gps_arrived_flag;
extern double target_lat, target_lon;
extern float target_yaw;

// vision.c → 导航和显示
extern uint8 ptz_auto_mode, mission_completed, vision_distance;

// gimbal.c → 视觉和显示
extern float ptz_pan_angle, ptz_tilt_angle;

// chassis.c 中定义。导航或视觉写目标轮速，底盘负责平滑、闭环和输出。
extern int left_target_cmd, right_target_cmd;
extern int32 left_pwm, right_pwm;
extern uint8 encoder_sample_valid;

// display.c 中定义。各业务模块更新提示文本，UI_Update 统一绘制。
extern char ui_prompt[30];

#endif /* DELIVERY_ROBOT_H */
