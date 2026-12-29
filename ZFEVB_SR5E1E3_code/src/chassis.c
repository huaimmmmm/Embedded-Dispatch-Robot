// 底盘。左右轮目标先经斜坡，再用编码器反馈计算 PWM，最后检查堵转。
#include "robot.h"

// --- 底盘运动控制指令 ---
int left_target_cmd = 0, right_target_cmd = 0;               // 左右轮期望速度
float left_target_smooth = 0.0f, right_target_smooth = 0.0f; // 经过斜坡缓冲的期望速度
float step_limit = 0.8f;                                     // 斜坡函数步长限制，控制加减速平滑度

// --- 底盘内环速度 PID 参数 ---
float Kp = 150.0, Ki = 15.0, Kd = 20.0;     // 速度环 PID 参数
int left_last_err = 0, left_integral = 0;   // 左轮 PID 历史误差与积分器
int right_last_err = 0, right_integral = 0; // 右轮 PID 历史误差与积分器
static int stall_count = 0;
static uint8 motor_output_valid = 1;
int32 left_pwm = 0, right_pwm = 0; // 最终输出到电机的 PWM 占空比

/**
 * @brief 设置左电机方向及 PWM，并记录驱动接口执行结果
 * @param pwm 有符号 PWM 指令，符号控制电机方向
 * @return 无返回值。
 */
void set_left_motor(int32 pwm);
/**
 * @brief 设置右电机方向及 PWM，并记录驱动接口执行结果
 * @param pwm 有符号 PWM 指令，符号控制电机方向
 * @return 无返回值。
 */
void set_right_motor(int32 pwm);
/**
 * @brief 计算单侧轮速闭环 PWM 并更新平滑、积分及历史误差
 * @param kp_val 轮速比例增益
 * @param ki_val 轮速积分增益
 * @param kd_val 轮速微分增益
 * @param target_cmd 目标编码器脉冲速度
 * @param target_smooth 经过斜坡平滑后的目标速度
 * @param real_pulse 本周期实测编码器脉冲
 * @param history_integral 输入输出参数，累计积分误差
 * @param history_last_err 输入输出参数，保存上次误差
 * @param current_pwm 当前 PWM 输出，用于输出变化限制
 * @return 计算结果或当前状态值。
 */
int32 calculate_motor_pwm(float kp_val, float ki_val, float kd_val, int target_cmd, float target_smooth,
                          int16 real_pulse, int *history_integral, int *history_last_err, int32 current_pwm);

// ------------------------------------------------------------------------------
// 底盘速度解算与执行
// ------------------------------------------------------------------------------
/**
 * @brief 执行轮速闭环控制，并在保护要求下强制零输出
 * @return 无返回值。
 */
void Chassis_Task(void)
{
    if (Mission_ForceZeroOutput())
    {
        Chassis_ResetOutput();
        if (!motor_output_valid)
        {
            Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_INTERNAL);
        }
        Mission_ObserveChassis(encoder_sample_valid && motor_output_valid);
        return;
    }
    // 1. 斜坡缓冲限幅限制突变
    if (left_target_smooth < left_target_cmd)
    {
        left_target_smooth += step_limit;
        if (left_target_smooth > left_target_cmd)
        {
            left_target_smooth = left_target_cmd;
        }
    }
    else if (left_target_smooth > left_target_cmd)
    {
        left_target_smooth -= step_limit;
        if (left_target_smooth < left_target_cmd)
        {
            left_target_smooth = left_target_cmd;
        }
    }

    if (right_target_smooth < right_target_cmd)
    {
        right_target_smooth += step_limit;
        if (right_target_smooth > right_target_cmd)
        {
            right_target_smooth = right_target_cmd;
        }
    }
    else if (right_target_smooth > right_target_cmd)
    {
        right_target_smooth -= step_limit;
        if (right_target_smooth < right_target_cmd)
        {
            right_target_smooth = right_target_cmd;
        }
    }

    // 2. 内环速度 PID 计算
    left_pwm = calculate_motor_pwm(Kp, Ki, Kd, left_target_cmd, left_target_smooth, left_pulse,
                                   &left_integral, &left_last_err, left_pwm);

    right_pwm = calculate_motor_pwm(Kp, Ki, Kd, right_target_cmd, right_target_smooth, right_pulse,
                                    &right_integral, &right_last_err, right_pwm);

    // 3. 原堵转条件保留，故障交给统一停止入口，停止视觉和导航。
    if ((abs(left_pwm) > 3000 && abs(left_pulse) < 2) || (abs(right_pwm) > 3000 && abs(right_pulse) < 2))
    {
        stall_count++;
    }
    else
    {
        stall_count = 0;
    }

    if (stall_count > 50)
    {
        Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_STALL);
    }

    // 4. 驱动输出
    motor_output_valid = 1;
    set_left_motor(left_pwm);
    set_right_motor(right_pwm);
    if (!motor_output_valid)
    {
        Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_INTERNAL);
    }
    Mission_ObserveChassis(encoder_sample_valid && motor_output_valid);
}

// ------------------------------------------------------------------------------
// 位置式轮速 PID。上一轮 PWM 用于抑制积分饱和，输出限幅 ±6000。
// ------------------------------------------------------------------------------
/**
 * @brief 计算单侧轮速闭环 PWM 并更新平滑、积分及历史误差
 * @param kp_val 轮速比例增益
 * @param ki_val 轮速积分增益
 * @param kd_val 轮速微分增益
 * @param target_cmd 目标编码器脉冲速度
 * @param target_smooth 经过斜坡平滑后的目标速度
 * @param real_pulse 本周期实测编码器脉冲
 * @param history_integral 输入输出参数，累计积分误差
 * @param history_last_err 输入输出参数，保存上次误差
 * @param current_pwm 当前 PWM 输出，用于输出变化限制
 * @return 计算结果或当前状态值。
 */
int32 calculate_motor_pwm(float kp_val, float ki_val, float kd_val, int target_cmd, float target_smooth,
                          int16 real_pulse, int *history_integral, int *history_last_err, int32 current_pwm)
{
    int err = (int)target_smooth - real_pulse;
    int current_integral = *history_integral;

    // 静态死区消除积分
    if (target_cmd == 0 && target_smooth == 0.0f && err >= -1 && err <= 1)
    {
        current_integral = 0;
        err = 0;
    }
    else
    {
        // 积分抗饱和处理
        if (current_pwm >= 6000 && err > 0)
        { /* do nothing */
        }
        else if (current_pwm <= -6000 && err < 0)
        { /* do nothing */
        }
        else
        {
            current_integral += err;
        }
    }

    if (current_integral > 300)
    {
        current_integral = 300;
    }
    else if (current_integral < -300)
    {
        current_integral = -300;
    }

    int32 output_pwm = (int32)(kp_val * err + ki_val * current_integral + kd_val * (err - *history_last_err));

    *history_last_err = err;
    *history_integral = current_integral;

    if (output_pwm > 6000)
    {
        output_pwm = 6000;
    }
    else if (output_pwm < -6000)
    {
        output_pwm = -6000;
    }

    return output_pwm;
}

// ------------------------------------------------------------------------------
// 驱动输出函数封装
// ------------------------------------------------------------------------------
/**
 * @brief 设置左电机方向及 PWM，并记录驱动接口执行结果
 * @param pwm 有符号 PWM 指令，符号控制电机方向
 * @return 无返回值。
 */
void set_left_motor(int32 pwm)
{
    const uint8 d1 = pwm < 0 ? 1 : 0;
    const uint8 d2 = pwm > 0 ? 1 : 0;
    if (zf_gpio_set_level(D9, d1) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
    if (zf_gpio_set_level(D8, d2) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
    if (pwm < 0)
    {
        pwm = -pwm;
    }
    if (pwm > 6000)
    {
        pwm = 6000;
    }
    if (zf_pwm_set_duty(PWM_TIM3_CH2_E2, pwm) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
}

/**
 * @brief 设置右电机方向及 PWM，并记录驱动接口执行结果
 * @param pwm 有符号 PWM 指令，符号控制电机方向
 * @return 无返回值。
 */
void set_right_motor(int32 pwm)
{
    const uint8 d1 = pwm > 0 ? 1 : 0;
    const uint8 d2 = pwm < 0 ? 1 : 0;
    if (zf_gpio_set_level(B1, d1) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
    if (zf_gpio_set_level(C5, d2) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
    if (pwm < 0)
    {
        pwm = -pwm;
    }
    if (pwm > 6000)
    {
        pwm = 6000;
    }
    if (zf_pwm_set_duty(PWM_TIM3_CH1_E4, pwm) != ZF_NO_ERROR)
    {
        motor_output_valid = 0;
    }
}

/**
 * @brief 清零目标轮速、控制器历史状态与底盘硬件输出
 * @return 无返回值。
 */
void Chassis_ResetOutput(void)
{
    left_target_cmd = right_target_cmd = 0;
    left_target_smooth = right_target_smooth = 0;
    left_integral = right_integral = left_last_err = right_last_err = 0;
    left_pwm = right_pwm = 0;
    stall_count = 0;
    motor_output_valid = 1;
    set_left_motor(0);
    set_right_motor(0);
}
