// 云台舵机。输入单位为度，水平限位 ±135°，俯仰限位 ±81°。
#include "robot.h"

// --- 云台控制参数 ---
float ptz_pan_angle = 0.0f;  // 云台水平角度 (Pan: -135.0 ~ 135.0)
float ptz_tilt_angle = 0.0f; // 云台俯仰角度 (Tilt: 实际限位 ±81°)
int32 ptz_center_duty = 750; // 舵机物理中位脉宽 (默认 1500us 对应 750)

/**
 * @brief 初始化云台 PWM 并设置初始角度
 * @return 无返回值。
 */
void PTZ_Init(void)
{
    zf_pwm_channel_init(PWM_TIM4_CH2_H13, ptz_center_duty);
    zf_pwm_channel_init(PWM_TIM16_CH1_E8, ptz_center_duty);

    ptz_pan_angle = 0.0f;
    ptz_tilt_angle = 0.0f;

    zf_delay_ms(1000);
}

/**
 * @brief 限制云台目标角度并更新对应舵机 PWM
 * @param pan_deg 水平目标角度，单位度
 * @param tilt_deg 俯仰目标角度，单位度
 * @return 无返回值。
 */
void PTZ_Set_Angle(float pan_deg, float tilt_deg)
{
    if (pan_deg > 135.0f)
    {
        pan_deg = 135.0f;
    }
    if (pan_deg < -135.0f)
    {
        pan_deg = -135.0f;
    }

    if (tilt_deg > 81.0f)
    {
        tilt_deg = 81.0f;
    }
    if (tilt_deg < -81.0f)
    {
        tilt_deg = -81.0f;
    }

    int32 pan_duty = ptz_center_duty - (int32)((pan_deg / 135.0f) * 500);
    int32 tilt_duty = ptz_center_duty + (int32)((tilt_deg / 90.0f) * 500);

    zf_pwm_set_duty(PWM_TIM4_CH2_H13, pan_duty);
    zf_pwm_set_duty(PWM_TIM16_CH1_E8, tilt_duty);

    ptz_pan_angle = pan_deg;
    ptz_tilt_angle = tilt_deg;
}
