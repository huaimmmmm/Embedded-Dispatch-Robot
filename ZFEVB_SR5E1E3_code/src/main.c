// 单主循环。串口 ISR 搬字节，所有业务命令在这里串行执行。
#include "robot.h"
#include "linux_uart.h"

/**
 * @brief 按采样、通信、保护和控制顺序运行 MCU 主循环
 * @return 进程退出码，零表示正常结束。
 */
int main(void)
{
    System_Init();
    for (;;)
    {
        Sensor_Update();
        Vision_UpdateSnapshot();
        LinuxUart_Process();
        Mission_BeforeControl();
        Navigation_Task();
        Vision_Track_Task();
        Chassis_Task();
        Mission_AfterControl();
        UI_Update();
        zf_delay_ms(20);
    }
}
