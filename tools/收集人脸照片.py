# 单独在 OpenMV 上运行的样本采集工具。主程序不导入此脚本。
# 默认写入 ZLTech/s1/20.pgm 至 1.pgm。先备份同名样本，避免覆盖。
import sensor, image, pyb

RED_LED_PIN = 1         # 红灯引脚
BLUE_LED_PIN = 3        # 蓝灯引脚
SAVE_PATH = 'ZLTech'    # 图片保存的位置
num = 1                 # 设置被拍摄者序号

n = 20  # 设置每个人拍摄图片数量。

# 初始化函数
def init_setup():
    global sensor
    sensor.reset()
    sensor.set_pixformat(sensor.GRAYSCALE)
    sensor.set_framesize(sensor.B128X128)
    sensor.set_windowing((92,112))
    sensor.skip_frames(10)
    sensor.skip_frames(time=2000)

# 主函数
def main():
    global n
    # 连续拍摄n张照片
    while (n):
        # 红灯亮，准备
        pyb.LED(RED_LED_PIN).on()
        sensor.skip_frames(time=3000)   # 等待3s

        # 红灯灭，蓝灯亮，拍照
        pyb.LED(RED_LED_PIN).off()
        pyb.LED(BLUE_LED_PIN).on()

        # 保存截取到的图片到U盘
        print("正在保存第 %d 张..." % (21 - n))
        sensor.snapshot().save("%s/s%s/%s.pgm" % (SAVE_PATH, num, n))

        # ========================================================
        # 每张照片保存后同步文件系统。
        # ========================================================
        pyb.sync()

        n -= 1
        pyb.LED(BLUE_LED_PIN).off()     # 蓝灯灭

    print("采集完成！请拔插一次 USB 线，然后再查看图片。")

# 程序入口
if __name__ == '__main__':
    init_setup()
    try:
        main()
    except Exception as e:
        print("发生错误:", e)
