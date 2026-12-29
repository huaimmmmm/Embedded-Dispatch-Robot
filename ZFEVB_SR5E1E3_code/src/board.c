// 上电与输入。先初始化外设，再静止采样 50 次估计陀螺仪零偏。
#include "robot.h"
#include "linux_uart.h"

volatile uint8 key_c7_hold = 0, key_c8_hold = 0, key_c9_hold = 0,
               key_c10_hold = 0; // 低电平按住标志，无长按计时
volatile uint8 key_c7_click = 0, key_c8_click = 0, key_c9_click = 0,
               key_c10_click = 0; // 下降沿事件，业务消费后清零

// ------------------------------------------------------------------------------
// 系统基础外设初始化
// ------------------------------------------------------------------------------
/**
 * @brief 按硬件依赖顺序初始化外设并建立任务及串口运行条件
 * @return 无返回值。
 */
void System_Init(void)
{
    zf_system_clock_init(SYSTEM_CLOCK_300M);
    // UART3 交给 Linux。旧调试输出已在库适配层屏蔽，防止文本混入协议。

    uint32_t boot_seed = 0x9e3779b9u;
    int hardware_ok = 1;

    // DWT 硬件周期计数器初始化
    *(volatile uint32 *)0xE000EDFC |= 0x01000000;
    *(volatile uint32 *)0xE0001004 = 0;
    *(volatile uint32 *)0xE0001000 |= 1;

    zf_delay_ms(100);
    printf("\r\n--- System Booting ---\r\n");

    // GPIO 与驱动 PWM 初始化
    zf_gpio_init(D9, GPO_PUSH_PULL, GPIO_LOW);
    zf_gpio_init(D8, GPO_PUSH_PULL, GPIO_LOW);
    zf_gpio_init(B1, GPO_PUSH_PULL, GPIO_LOW);
    zf_gpio_init(C5, GPO_PUSH_PULL, GPIO_LOW);
    zf_gpio_init(C7, GPI_PULL_UP, GPIO_HIGH);
    zf_gpio_init(C8, GPI_PULL_UP, GPIO_HIGH);
    zf_gpio_init(C9, GPI_PULL_UP, GPIO_HIGH);
    zf_gpio_init(C10, GPI_PULL_UP, GPIO_HIGH);

    zf_pwm_module_init(PWM_TIM3, PWM_ALIGNMENT_EDGE, 13000);
    zf_pwm_channel_init(PWM_TIM3_CH2_E2, 0);
    zf_pwm_channel_init(PWM_TIM3_CH1_E4, 0);

    // 状态指示灯初始化 (默认熄灭)
    zf_pwm_channel_init(PWM_TIM3_CH3_H0, PWM_DUTY_MAX);

    // 编码器与定时器中断初始化
    zf_encoder_init(ENCODER_TIM5, ENCODER_MODE_QUADRATURE, ENCODER_TIM5_A_PLUS_I1, ENCODER_TIM5_B_DIR_I3);
    zf_encoder_init(ENCODER_TIM8, ENCODER_MODE_QUADRATURE, ENCODER_TIM8_A_PLUS_I0, ENCODER_TIM8_B_DIR_I2);
    zf_pit_ms_init(PIT_TIM1, 10, pit_handler_10ms, NULL);

    // 屏幕初始化及静态 UI 框架绘制
    printf("Init IPS200 Display...\r\n");
    ips200_init(IPS200_TYPE_SPI);
    ips200_clear();

    ips200_show_string(0, 32, "Yaw   :");
    ips200_show_string(0, 48, "T_Yaw :");
    ips200_show_string(0, 64, "N_Err :");
    ips200_show_string(0, 80, "G_Dist:");
    ips200_show_string(0, 96, "----------------");

    ips200_show_string(0, 112, "P_Ang :");
    ips200_show_string(0, 128, "T_Ang :");
    ips200_show_string(0, 144, "V_Dist:");
    ips200_show_string(0, 160, "----------------");

    ips200_show_string(0, 176, "L_Spd :");
    ips200_show_string(0, 192, "R_Spd :");

    ips200_show_string(0, 208, "-- GNSS Info --");
    ips200_show_string(0, 224, "State :");
    ips200_show_string(0, 240, "Lon   :");
    ips200_show_string(0, 256, "Lat   :");
    ips200_show_string(0, 272, "Sats  :");
    ips200_show_string(96, 272, "TGT:");

    // 云台 PWM 初始化 (50Hz)
    zf_pwm_module_init(PWM_TIM4, PWM_ALIGNMENT_EDGE, 50);
    zf_pwm_module_init(PWM_TIM16, PWM_ALIGNMENT_EDGE, 50);
    PTZ_Init();

    // 视觉链路为 MCU UART2 ↔ OpenMV UART3，接收解析见 vision.c。
    zf_uart_init(UART_2, 115200, UART2_TX_A7, UART2_RX_A6);
    zf_uart_set_interrupt_callback(UART_2, uart2_rx_callback, NULL);
    zf_uart_set_interrupt_config(UART_2, UART_INTERRUPT_CONFIG_RX_ENABLE);

    // 传感器初始化与零偏校准
    printf("Init GNSS Module...\r\n");
    gnss_init(GNSS_TYPE_TAU1201);

    printf("Init IMU660RB...\r\n");
    if (imu660rb_init() != ZF_NO_ERROR)
    {
        hardware_ok = 0;
    }

    printf("\r\n>>> Calibrating IMU, please keep the vehicle static for 1s <<<\r\n");
    imu660rb_measurement_data_struct temp_raw = {0};
    imu660rb_physical_data_struct temp_phys;
    for (int i = 0; i < 50; i++)
    {
        if (imu660rb_get_gyro(&temp_raw) != ZF_NO_ERROR ||
            imu660rb_get_physical_gyro(&temp_raw, IMU_GYRO_RANGE_DEFAULT, &temp_phys) != ZF_NO_ERROR)
        {
            hardware_ok = 0;
        }
        else
        {
            gyro_z_offset += temp_phys.z;
        }
        // 仅作启动扰动标识，不是保证唯一的计数器或随机源。
        boot_seed ^= (uint32_t)(uint16_t)temp_raw.x | ((uint32_t)(uint16_t)temp_raw.y << 16);
        boot_seed ^= (uint32_t)(uint16_t)temp_raw.z + *(volatile uint32 *)0xE0001004;
        boot_seed ^= boot_seed << 13;
        boot_seed ^= boot_seed >> 17;
        boot_seed ^= boot_seed << 5;
        zf_delay_ms(20);
    }
    gyro_z_offset /= 50.0f;

    last_cycles = *(volatile uint32 *)0xE0001004;
    if (!LinuxUart_Init())
    {
        hardware_ok = 0;
    }
    Mission_Init(boot_seed | 1u, hardware_ok);
    sprintf(ui_prompt, "%-20s", hardware_ok ? "Wait Linux Target" : "Hardware Fault");
}

// ------------------------------------------------------------------------------
// 每 10 ms 采样一次。记录按下边沿和当前电平，按键含义由各任务解释。
// ------------------------------------------------------------------------------
/**
 * @brief 由定时中断更新按键状态和任务时钟
 * @param event 驱动回调事件标识
 * @param ptr 驱动回调上下文
 * @return 无返回值。
 */
void pit_handler_10ms(uint32 event, void *ptr)
{
    (void)event;
    (void)ptr;
    Mission_Clock10ms();
    static uint8 last_c7 = 1, last_c8 = 1, last_c9 = 1, last_c10 = 1;
    uint8 cur_c7 = zf_gpio_get_level(C7), cur_c8 = zf_gpio_get_level(C8);
    uint8 cur_c9 = zf_gpio_get_level(C9), cur_c10 = zf_gpio_get_level(C10);

    key_c7_hold = (cur_c7 == 0) ? 1 : 0;
    key_c8_hold = (cur_c8 == 0) ? 1 : 0;
    key_c9_hold = (cur_c9 == 0) ? 1 : 0;
    key_c10_hold = (cur_c10 == 0) ? 1 : 0;

    if (last_c7 == 1 && cur_c7 == 0)
    {
        key_c7_click = 1;
    }
    if (last_c8 == 1 && cur_c8 == 0)
    {
        key_c8_click = 1;
    }
    if (last_c9 == 1 && cur_c9 == 0)
    {
        key_c9_click = 1;
    }
    if (last_c10 == 1 && cur_c10 == 0)
    {
        key_c10_click = 1;
    }

    last_c7 = cur_c7;
    last_c8 = cur_c8;
    last_c9 = cur_c9;
    last_c10 = cur_c10;
}

// ==========================================================================================================
// ======================================= 智能派件车 - 引脚备忘录 =======================================
// ==========================================================================================================
//
// [1. 左侧动力组 (1号 TB6612 驱动模块)]
// 左轮方向控制1 | PD9      | GPO_PUSH_PULL (推挽输出)     | 接 AIN2 & BIN1
// 左轮方向控制2 | PD8      | GPO_PUSH_PULL (推挽输出)     | 接 AIN1 & BIN2
// 左轮速度控制  | PE2      | PWM_TIM3_CH2_E2  (定时器3)   |
//
// [2. 右侧动力组 (2号 TB6612/AT8236 驱动模块)]
// 右轮方向控制1 | PB1      | GPO_PUSH_PULL (推挽输出)     | 接 AIN2 & BIN1
// 右轮方向控制2 | PC5      | GPO_PUSH_PULL (推挽输出)     | 接 AIN1 & BIN2
// 右轮速度控制  | PE4      | PWM_TIM3_CH1_E4  (定时器3)   | 接 PWMA & PWMB
//
// [3. 编码器反馈组]
// 左轮编码器 A相| PI1      | TIM5_CH1 (编码器5)
// 左轮编码器 B相| PI3      | TIM5_CH2 (编码器5)
// 右轮编码器 A相| PI0      | TIM8_CH1 (编码器8)
// 右轮编码器 B相| PI2      | TIM8_CH2 (编码器8)
//
// [4. 二维云台控制组]
// 云台左右 (Pan) | PH13     | PWM_TIM4_CH2_H13 (定时器4)
// 云台上下 (Tilt)| PE8      | PWM_TIM16_CH1_E8 (定时器16)
//
// [5. 人机交互组]
// 独立按键 1~4  | PC7~PC10 | GPI_PULL_UP (上拉输入)       |
// RGB 状态灯    | PH0      | PWM_TIM3_CH3_H0  (定时器3)   |
//
// [6. IMU660RB 六轴姿态传感器 (SPI 模式)]
// SPI 时钟      | PD10     | SPI3_SCK
// SPI 数据输出  | PD12     | SPI3_MOSI
// SPI 数据输入  | PD11     | SPI3_MISO
// SPI 片选      | PD7      | CS Pin
//
// [7. IPS200 2.0寸 显示屏 (SPI 模式)]
// SPI 时钟      | PG5      | SPI4_SCK_G5
// SPI 数据线    | PG7      | SPI4_MOSI_G7
// 屏幕复位      | PG6      | RES/RST
// 数据命令选择  | PH1      | DC/RS
// 屏幕片选      | PH12     | CS
// 屏幕背光      | 3.3V 排针| 物理常亮
//
// [8. GNSS 卫星导航模块 (UART 串口模式)]
// 主控接收 RX   | PF2      | UART1_RX_F2 (接模块 TX)
// 主控发送 TX   | PF3      | UART1_TX_F3 (接模块 RX)
//
// [9. OpenMV 视觉通信组 (UART 串口模式)]
// 串口发送 TX   | PA7      | UART2_TX_A7 (接 OpenMV RX)
// 串口接收 RX   | PA6      | UART2_RX_A6 (接 OpenMV TX)
// ==========================================================================================================

// 单次远程任务模式保留 C8 停止，其他按键不再绕过远程就绪检查。
/**
 * @brief 原子取走本地停止按键事件，同时清理未使用的按键单击
 * @return 计算结果或当前状态值。
 */
int Board_TakeStopClick(void)
{
    const uint32_t irq = __get_PRIMASK();
    int pressed;
    __disable_irq();
    pressed = key_c8_click != 0;
    key_c7_click = key_c8_click = key_c9_click = key_c10_click = 0;
    __set_PRIMASK(irq);
    return pressed;
}

// [10. Linux 通信组] UART3 TX PE10 -> Linux RX，UART3 RX PE9 <- Linux TX。
// 原调试口不得同时接另一设备驱动 RX。接线及电平须按实物核对。
