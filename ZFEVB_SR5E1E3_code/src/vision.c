// OpenMV 数据接收与视觉控制。中断更新观测，主循环决定如何使用。
#include "robot.h"

// --- 视觉通信与追踪控制 ---
uint8 vision_type = 0;     // OpenMV 帧类型 (0:丢失, 1:发现色块, 2:距离满足, 4:核验成功)
int8 vision_x_err = 0;     // 视觉画面 X 轴像素偏差
int8 vision_y_err = 0;     // 视觉画面 Y 轴像素偏差
uint8 vision_distance = 0; // 目标估算距离 (cm)

uint8 ptz_auto_mode = 0;     // 云台自动追踪模式使能标志位
uint8 mission_completed = 0; // 成功后锁存，灯灭后仍为 1
// 云台追踪专用 PD 参数
float ptz_Kp = 0.08f; // 云台追踪比例系数
float ptz_Kd = 0.03f; // 云台追踪微分系数
int8 last_vision_x_err = 0;
int8 last_vision_y_err = 0;

// ISR 发布一帧观测，主循环在短临界区取得一致快照。
static volatile uint8_t published_type, published_distance;
static volatile int8_t published_x, published_y;
static volatile uint32_t published_revision, published_ms;
static uint32_t consumed_revision, start_revision, consumed_ms;

/**
 * @brief 原子复制中断发布的完整视觉数据供主循环使用
 * @return 无返回值。
 */
void Vision_UpdateSnapshot(void)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    if (published_revision != consumed_revision)
    {
        vision_type = published_type;
        vision_x_err = published_x;
        vision_y_err = published_y;
        vision_distance = published_distance;
        consumed_revision = published_revision;
        consumed_ms = published_ms;
    }
    __set_PRIMASK(irq);
}

/**
 * @brief 记录本次视觉任务的帧序号起点，隔离旧数据
 * @return 无返回值。
 */
void Vision_BeginMission(void)
{
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    start_revision = published_revision;
    __set_PRIMASK(irq);
    vision_type = 0;
    vision_x_err = vision_y_err = 0;
    vision_distance = 0;
}

/**
 * @brief 返回当前视觉快照的年龄，无有效快照时返回失效年龄
 * @return 计算结果或当前状态值。
 */
uint32_t Vision_AgeMs(void)
{
    return Mission_NowMs() - consumed_ms;
}

/**
 * @brief 检查视觉帧是否属于本次任务且未超过指定有效期
 * @param max_age_ms 可接受的最大帧年龄，单位毫秒
 * @return 计算结果或当前状态值。
 */
int Vision_IsFresh(uint32_t max_age_ms)
{
    const uint32_t delta = consumed_revision - start_revision;
    return consumed_revision != 0 && delta != 0 && delta < 0x80000000u && Vision_AgeMs() < max_age_ms;
}

// 8 字节帧为 FF FE、类型、带符号 X/Y、距离、保留、累加校验。
// 与 OpenMV 的 send_vision_data 对读。校验仅覆盖第 2 至 6 字节，取低 8 位。
/**
 * @brief 在视觉串口中断中组帧并发布校验通过的数据快照
 * @param event 驱动回调事件标识
 * @param ptr 驱动回调上下文
 * @return 无返回值。
 */
void uart2_rx_callback(uint32 event, void *ptr)
{
    (void)event;
    (void)ptr;

    uint8 rx_byte;
    static uint8 state = 0;
    static uint8 buffer[8];
    static uint8 sum = 0;

    while (zf_uart_query_byte(UART_2, &rx_byte) == ZF_NO_ERROR)
    {
        switch (state)
        {
        case 0:
            if (rx_byte == 0xFF)
            {
                state = 1;
                sum = 0;
            }
            break; // Frame Header 1
        case 1:
            if (rx_byte == 0xFE)
            {
                state = 2;
            }
            else
            {
                state = 0;
            }
            break; // Frame Header 2
        case 2:
            buffer[2] = rx_byte;
            sum += rx_byte;
            state = 3;
            break; // Target Type
        case 3:
            buffer[3] = rx_byte;
            sum += rx_byte;
            state = 4;
            break; // X Err
        case 4:
            buffer[4] = rx_byte;
            sum += rx_byte;
            state = 5;
            break; // Y Err
        case 5:
            buffer[5] = rx_byte;
            sum += rx_byte;
            state = 6;
            break; // Distance
        case 6:
            buffer[6] = rx_byte;
            sum += rx_byte;
            state = 7;
            break; // Reserved
        case 7:
            if (sum == rx_byte) // Checksum Verify
            {
                published_type = buffer[2];
                published_x = (int8)buffer[3];
                published_y = (int8)buffer[4];
                published_distance = buffer[5];
                published_ms = Mission_NowMs();
                ++published_revision;
                if (!published_revision)
                {
                    ++published_revision;
                }
            }
            state = 0;
            break;
        default:
            state = 0;
            break;
        }
    }
}

// ------------------------------------------------------------------------------
// 视觉跟随与云台伺服逻辑
// ------------------------------------------------------------------------------
/**
 * @brief 按视觉搜索、接近和停车阶段更新底盘与云台指令
 * @return 无返回值。
 */
void Vision_Track_Task(void)
{
    static float scan_dir = 1.0f;
    static float scan_speed = 1.5f;

    static uint8 sweep_count = 0;
    static uint32 spin_timer = 0;

    if (!Mission_MotionAllowed())
    {
        return;
    }
    if (gps_arrived_flag)
    {
        Mission_EnterVision();
        sweep_count = 0;
        spin_timer = 0;
    }

    if (ptz_auto_mode == 1)
    {
        if (vision_type == 1)
        {
            // 目标追踪状态
            sweep_count = 0;
            spin_timer = 0;

            float pan_comp = (vision_x_err * ptz_Kp) + ((vision_x_err - last_vision_x_err) * ptz_Kd);
            float tilt_comp = (vision_y_err * ptz_Kp) + ((vision_y_err - last_vision_y_err) * ptz_Kd);

            last_vision_x_err = vision_x_err;
            last_vision_y_err = vision_y_err;

            float target_pan = ptz_pan_angle + pan_comp;
            float target_tilt = ptz_tilt_angle + tilt_comp;
            PTZ_Set_Angle(target_pan, target_tilt);

            // 底盘联动逻辑
            float chassis_turn_Kp = 0.2f;
            int turn_comp = (int)(ptz_pan_angle * chassis_turn_Kp);

            if (turn_comp > 15)
            {
                turn_comp = 15;
            }
            if (turn_comp < -15)
            {
                turn_comp = -15;
            }

            int base_speed = 0;
            if (vision_distance > 40)
            {
                base_speed = 8;
            }
            else if (vision_distance < 20 && vision_distance > 0)
            {
                base_speed = -6;
            }
            else
            {
                base_speed = 0;
            }

            left_target_cmd = base_speed + turn_comp;
            right_target_cmd = base_speed - turn_comp;
            target_yaw = yaw_angle;
        }
        else if (vision_type == 2)
        {
            // 类型 2 表示视觉要求停车并抬头，零目标值不等于编码器已确认停稳。
            left_target_cmd = 0;
            right_target_cmd = 0;
            target_yaw = yaw_angle;

            PTZ_Set_Angle(0.0f, -30.0f);
            sprintf(ui_prompt, "%-20s", "Look for Face...");
        }
        else if (vision_type == 4)
        {
            // 先禁止运动，Mission_AfterControl 根据当前轮速和核验阶段决定能否点灯。
            left_target_cmd = right_target_cmd = 0;
            target_yaw = yaw_angle;
        }
        else
        {
            // 正常丢失为类型 0，其他未识别值也走此分支。云台扫到边界四次后底盘转动。
            last_vision_x_err = 0;
            last_vision_y_err = 0;

            if (spin_timer > 0)
            {
                // 底盘原地旋转搜索
                PTZ_Set_Angle(0.0f, 0.0f);
                left_target_cmd = 8;
                right_target_cmd = -8;

                spin_timer--;
                if (spin_timer == 0)
                {
                    sweep_count = 0;
                    target_yaw = yaw_angle;
                }
            }
            else
            {
                // 云台水平扫描
                float next_pan = ptz_pan_angle + (scan_dir * scan_speed);
                if (next_pan >= 90.0f)
                {
                    next_pan = 90.0f;
                    scan_dir = -1.0f;
                    sweep_count++;
                }
                else if (next_pan <= -90.0f)
                {
                    next_pan = -90.0f;
                    scan_dir = 1.0f;
                    sweep_count++;
                }

                PTZ_Set_Angle(next_pan, 0.0f);

                left_target_cmd = 0;
                right_target_cmd = 0;
                target_yaw = yaw_angle;

                if (sweep_count >= 4)
                {
                    spin_timer = 50;
                }
            }
        }
    }
    else
    {
        PTZ_Set_Angle(0.0f, 0.0f);
        last_vision_x_err = 0;
        last_vision_y_err = 0;
        sweep_count = 0;
        spin_timer = 0;
    }
}
