// IPS200 动态显示。静态标签在 board.c 初始化；Mode 仅显示导航枚举。
#include "robot.h"

char ui_prompt[30] = "System Ready. "; // UI 状态提示字符缓存

// ------------------------------------------------------------------------------
// 屏幕 UI 刷新逻辑
// ------------------------------------------------------------------------------
/**
 * @brief 将当前导航、视觉与任务信息刷新到本地屏幕
 * @return 无返回值。
 */
void UI_Update(void)
{
    static int print_count = 0;
    if (print_count++ % 5 == 0) // 降采样刷新，避免堵塞总线
    {
        if (current_state == STATE_IDLE)
        {
            ips200_show_string(0, 0, "[Mode: IDLE]        ");
        }
        else if (current_state == STATE_TEACHING)
        {
            ips200_show_string(0, 0, "[Mode: TEACHING]    ");
        }
        else if (current_state == STATE_NAVIGATING)
        {
            ips200_show_string(0, 0, "[Mode: NAVIGATING]  ");
        }

        ips200_show_string(0, 16, ui_prompt);

        ips200_show_float(72, 32, yaw_angle, 3, 2);
        ips200_show_float(72, 48, target_yaw, 3, 2);
        ips200_show_float(72, 64, nav_yaw_error, 3, 2);
        ips200_show_float(72, 80, nav_distance, 4, 1);

        ips200_show_float(72, 112, ptz_pan_angle, 4, 1);
        ips200_show_float(72, 128, ptz_tilt_angle, 4, 1);
        ips200_show_uint(72, 144, vision_distance, 3);

        ips200_show_int(72, 176, left_pulse, 3);
        ips200_show_int(72, 192, right_pulse, 3);

        if (gnss_info.state == 1)
        {
            ips200_show_string(64, 224, "Valid  ");
        }
        else
        {
            ips200_show_string(64, 224, "Wait...");
        }

        ips200_show_float(64, 240, gnss_info.longitude, 3, 6);
        ips200_show_float(64, 256, gnss_info.latitude, 2, 6);
        ips200_show_uint(64, 272, gnss_info.satellite_used, 2);
        ips200_show_uint(144, 272, has_target, 1);
    }
}
