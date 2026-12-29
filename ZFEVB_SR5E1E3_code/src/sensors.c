// 每轮先算真实时间，再读轮速、积分航向并处理 GNSS。这里不驱动电机。
#include "robot.h"
#include <math.h>

// --- 传感器基础反馈数据 ---
uint8 encoder_sample_valid = 0;
int16 left_pulse = 0, right_pulse = 0; // 每次采样间隔内的编码器脉冲数
float gyro_z_offset = 0.0f;            // 陀螺仪Z轴零偏漂移值
float yaw_angle = 0.0f;                // 当前偏航角 (基于陀螺仪积分)
float real_dt = 0.02f;                 // 硬件定时器测得的单次循环周期 (单位为 s)
uint32 last_cycles = 0;                // 上一帧 DWT 计数器快照
double nav_distance = 0.0;             // 距目标点直线距离 (单位: m)
double nav_azimuth = 0.0;              // 目标点绝对方位角
double nav_yaw_error = 0.0;            // 航向误差角 (正数右偏，负数左偏)

// ------------------------------------------------------------------------------
// 传感器采集与数据解算
// ------------------------------------------------------------------------------
/**
 * @brief 采集 IMU、GNSS 和编码器数据，并上报硬件读取异常
 * @return 无返回值。
 */
void Sensor_Update(void)
{
    // 1. 测算实时控制周期
    uint32 current_cycles = *(volatile uint32 *)0xE0001004;
    real_dt = (float)(current_cycles - last_cycles) / 300000000.0f;
    if (real_dt <= 0.0f || real_dt > 0.1f)
    {
        real_dt = 0.02f;
    }
    last_cycles = current_cycles;

    // 2. 读取编码器速度反馈
    int16 left_pulse_raw = 0, right_pulse_raw = 0;
    const uint8 left_read = zf_encoder_get_count(ENCODER_TIM5, &left_pulse_raw);
    const uint8 right_read = zf_encoder_get_count(ENCODER_TIM8, &right_pulse_raw);
    const uint8 left_clear = zf_encoder_clear_count(ENCODER_TIM5);
    const uint8 right_clear = zf_encoder_clear_count(ENCODER_TIM8);
    encoder_sample_valid = left_read == ZF_NO_ERROR && right_read == ZF_NO_ERROR &&
                           left_clear == ZF_NO_ERROR && right_clear == ZF_NO_ERROR;
    if (!encoder_sample_valid)
    {
        Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_ENCODER);
    }
    left_pulse = -left_pulse_raw;
    right_pulse = right_pulse_raw;

    // 3. IMU 航向角积分
    imu660rb_measurement_data_struct gyro_raw;
    imu660rb_physical_data_struct gyro_phys;
    if (imu660rb_get_gyro(&gyro_raw) == ZF_NO_ERROR &&
        imu660rb_get_physical_gyro(&gyro_raw, IMU_GYRO_RANGE_DEFAULT, &gyro_phys) == ZF_NO_ERROR)
    {
        yaw_angle -= (gyro_phys.z - gyro_z_offset) * real_dt;
    }
    else
    {
        Robot_Emergency_Stop(ROBOT_STOP_FAULT, ROBOT_FAULT_INTERNAL);
    }

    // 4. 解析 GNSS 报文
    {
        const uint32_t irq = __get_PRIMASK();
        uint8 received;
        __disable_irq();
        received = gnss_flag;
        gnss_flag = 0;
        __set_PRIMASK(irq);
        if (received)
        {
            Mission_RecordGnss(gnss_data_parse() == ZF_NO_ERROR);
        }
    }

    Sensors_UpdateNavigation();
}

// SET_TARGET 或 START 也调用此函数，避免同一轮使用旧目标距离。
/**
 * @brief 用当前坐标和目标点重新计算距离、方位与航向误差
 * @return 无返回值。
 */
void Sensors_UpdateNavigation(void)
{
    if (has_target == 1 && gnss_info.state == 1)
    {
        nav_azimuth =
            gnss_get_two_points_azimuth(gnss_info.latitude, gnss_info.longitude, target_lat, target_lon);
        nav_distance =
            gnss_get_two_points_distance(gnss_info.latitude, gnss_info.longitude, target_lat, target_lon);

        if (!isfinite(nav_azimuth) || !isfinite(nav_distance) || nav_distance > 1000000.0 ||
            nav_distance < 0.0)
        {
            nav_yaw_error = NAN;
        }
        else
        {
            double temp_azim = nav_azimuth;
            if (temp_azim > 180.0)
            {
                temp_azim -= 360.0;
            }
            nav_yaw_error = temp_azim - yaw_angle;

            // 限制误差在 [-180, 180] 范围内
            int loop_guard = 10;
            while (nav_yaw_error > 180.0 && loop_guard-- > 0)
            {
                nav_yaw_error -= 360.0;
            }
            loop_guard = 10;
            while (nav_yaw_error < -180.0 && loop_guard-- > 0)
            {
                nav_yaw_error += 360.0;
            }
        }
    }
}
