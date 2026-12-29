// 保留原导航 PD 与视觉交接阈值。目标和启动由 mission.c 接入。
#include "robot.h"
#include <math.h>

SystemState current_state = STATE_IDLE; // 系统当前运行状态，上电默认待机
// --- 导航与定位解算参数 ---
uint8 has_target = 0;                      // 目标坐标有效标志位 (1: 有效, 0: 无效)
double target_lat = 0.0, target_lon = 0.0; // 目标点绝对经纬度坐标
float target_yaw = 0.0f;                   // 闭环控制的目标航向角
float turn_Kp = 0.3f, turn_Kd = 0.8f;      // 转向外环 PD 控制参数
float last_nav_yaw_error = 0.0f;           // 上一帧航向误差 (用于微分计算)
uint8 gps_arrived_flag = 0;                // GPS 导航完成触发标志 (触发视觉模块接管)

/**
 * @brief 校验远程导航条件并初始化本次航向控制状态
 * @return 计算结果或当前状态值。
 */
int Navigation_StartRemote(void)
{
    yaw_angle = 0.0f;
    target_yaw = 0.0f; // 发车前人工对北并保持车头方向。
    last_nav_yaw_error = 0.0f;
    Sensors_UpdateNavigation();
    if (!isfinite(nav_distance) || !isfinite(nav_yaw_error) || nav_distance < 0.0 || nav_distance > 1000000.0)
    {
        return 0;
    }
    current_state = STATE_NAVIGATING;
    sprintf(ui_prompt, "%-20s", "Navigating...");
    return 1;
}

/**
 * @brief 根据 GNSS 距离与航向误差生成底盘速度指令
 * @return 无返回值。
 */
void Navigation_Task(void)
{
    if (!Mission_MotionAllowed() || ptz_auto_mode || current_state != STATE_NAVIGATING)
    {
        return;
    }
    if (gnss_info.state == 1 && gnss_info.satellite_used > 4)
    {
        // 距离单位为米。进入 2.5 m 范围后由视觉接管，整单尚未结束。
        if (nav_distance > 2.5)
        {
            // 外环转向 PD 控制
            int turn_comp = (int)(nav_yaw_error * turn_Kp + (nav_yaw_error - last_nav_yaw_error) * turn_Kd);
            last_nav_yaw_error = nav_yaw_error;

            if (turn_comp > 6)
            {
                turn_comp = 6;
            }
            if (turn_comp < -6)
            {
                turn_comp = -6;
            }

            int base_speed = 10 - abs(turn_comp);
            if (base_speed < 0)
            {
                base_speed = 0;
            }

            // 航向偏差过大则原地转向
            if (abs((int)nav_yaw_error) > 80)
            {
                base_speed = 0;
                turn_comp = (nav_yaw_error > 0) ? 8 : -8;
            }

            left_target_cmd = base_speed + turn_comp;
            right_target_cmd = base_speed - turn_comp;
        }
        else
        {
            left_target_cmd = 0;
            right_target_cmd = 0;
            current_state = STATE_IDLE;
            sprintf(ui_prompt, "%-20s", "Arrived Target!");

            // 抵达目标阈值，置位标志位通知视觉模块
            gps_arrived_flag = 1;
        }
    }
    else
    {
        left_target_cmd = 0;
        right_target_cmd = 0;
    }
}
