# OpenMV 板端入口。先读 while True，再对照 MCU 的 src/vision.c。
# system_mode 是摄像头本地模式，串口另用 0 / 1 / 2 / 4 上报观测。
# 脚本自主采集和发帧，主控决定何时使用数据驱动云台和底盘。

import sensor, image, time, ustruct
from pyb import UART

# ==========================================
# 1. 硬件与通信初始化
# ==========================================
uart = UART(3, 115200)

# ==========================================
# 2. 核心参数设置
# ==========================================
RED_THRESHOLD = (39, 100, 11, 74, -56, 55)
K_FACTOR = 1400
DEAD_ZONE = 12

last_x_error = 0
last_y_error = 0

# 人脸识别参数
NUM_SUBJECTS = 1                             # 图像库中不同人数
NUM_SUBJECTS_IMGS = 20                       # 每人有几张样本图片
name_list = ['未知', 'VIP客户']              # 对应人的名字 (下标1是s1)

# 系统状态机
# 0 寻找红色目标，1 在灰度窗口做 LBP 比对，2 持续发送成功帧。
system_mode = 0
arrive_counter = 0

# 核验倒计时变量
verify_wait = 0

# ==========================================
# 3. 摄像头初始化 (初始为追击模式)
# ==========================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QQVGA)
sensor.skip_frames(time=2000)
sensor.set_auto_whitebal(False)
sensor.set_auto_gain(False)
clock = time.clock()


# 按色块像素数挑选最大候选目标。
def find_max(blobs):
    max_size = 0
    max_blob = None
    for blob in blobs:
        if blob.pixels() > max_size:
            max_blob = blob
            max_size = blob.pixels()
    return max_blob


# 8 字节帧。FF FE 后依次为类型、X、Y、估距、保留位及累加和。
# X/Y 用带符号字节。类型 0 丢失，1 跟踪，2 请求停车并保持抬头，4 核验通过。
def send_vision_data(target_type, x_err, y_err, distance):
    x_err = int(max(-128, min(127, x_err)))
    y_err = int(max(-128, min(127, y_err)))
    distance = int(max(0, min(255, distance)))

    checksum = (target_type + (x_err & 0xFF) + (y_err & 0xFF) + distance + 0x00) & 0xFF
    packet = ustruct.pack("<BBBbbBBB", 0xFF, 0xFE, target_type, x_err, y_err, distance, 0x00, checksum)
    uart.write(packet)

# ==========================================
# 4. 主循环
# ==========================================
print_counter = 0

while True:
    clock.tick()
    img = sensor.snapshot()

    # ----------------------------------------------------
    # 模式 0：追击红色目标
    # ----------------------------------------------------
    if system_mode == 0:
        blobs = img.find_blobs([RED_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)

        if blobs:
            max_blob = find_max(blobs)
            img.draw_rectangle(max_blob.rect(), color=(0, 255, 0))
            img.draw_cross(max_blob.cx(), max_blob.cy(), color=(0, 255, 0))

            # QQVGA 为 160 × 120。停车用死区处理后的横向误差，云台用平滑后的偏差。
            raw_x_error = max_blob.cx() - 80
            raw_y_error = max_blob.cy() - 60

            if abs(raw_x_error) < DEAD_ZONE: raw_x_error = 0
            if abs(raw_y_error) < DEAD_ZONE: raw_y_error = 0

            smooth_x_error = int((last_x_error * 0.3) + (raw_x_error * 0.7))
            smooth_y_error = int((last_y_error * 0.3) + (raw_y_error * 0.7))
            last_x_error, last_y_error = smooth_x_error, smooth_y_error

            # 色块宽高均值越大，估计距离越近。K_FACTOR 对应当前标记和镜头的标定。
            Lm = (max_blob.w() + max_blob.h()) / 2
            distance_cm = int(K_FACTOR / Lm) if Lm > 0 else 255

            # 连续 25 帧满足条件才发类型 2。这里能判断图像位置，无法测量轮速。
            if 20 <= distance_cm <= 40 and raw_x_error == 0:
                arrive_counter += 1
                if arrive_counter >= 25:
                    print(">>> 驻车成功！切换人脸核验模式 <<<")
                    send_vision_data(2, 0, 0, distance_cm) # 命令主板停车抬头

                    sensor.set_pixformat(sensor.GRAYSCALE)
                    sensor.set_framesize(sensor.B128X128)
                    sensor.set_windowing((92,112))
                    sensor.skip_frames(10)

                    system_mode = 1
                    verify_wait = 0
                    continue
            else:
                arrive_counter = 0

            send_vision_data(1, smooth_x_error, smooth_y_error, distance_cm)

            print_counter += 1
            if print_counter >= 5:
                print("【追击】 距:%dcm | X:%d" % (distance_cm, smooth_x_error))
                print_counter = 0
        else:
            last_x_error, last_y_error = 0, 0
            arrive_counter = 0
            send_vision_data(0, 0, 0, 0)

    # ----------------------------------------------------
    # 模式 1：对整个灰度窗口提取 LBP，逐张比较参考图
    # ----------------------------------------------------
    elif system_mode == 1:
        # 前 20 轮持续发送类型 2，给云台抬头留时间。未通过则从等待阶段重试。
        if verify_wait < 20:
            verify_wait += 1
            send_vision_data(2, 0, 0, 0) # 保持抬头姿势
            if verify_wait % 5 == 0:
                print("请注视摄像头，正在扫描...")
            time.sleep_ms(100)

        else:
            print("开始 LBP 特征比对...")
            d0 = img.find_lbp((0, 0, img.width(), img.height()))

            pmin = 999999
            match_num = 0

            for s in range(1, NUM_SUBJECTS + 1):
                dist = 0
                valid_count = 0
                for i in range(1, NUM_SUBJECTS_IMGS + 1):
                    try:
                        img_ref = image.Image("ZLTech/s%d/%d.pgm" % (s, i))
                        d1 = img_ref.find_lbp((0, 0, img_ref.width(), img_ref.height()))
                        dist += image.match_descriptor(d0, d1)
                        valid_count += 1
                    except Exception:
                        break

                # 缺图或特征提取失败时，不允许该组通过核验。
                if valid_count == 0 or valid_count != NUM_SUBJECTS_IMGS:
                    continue
                avg_dist = dist / valid_count
                print("S%d 差异度: %d" % (s, avg_dist))

                if avg_dist < pmin:
                    pmin = avg_dist
                    match_num = s

            if match_num > 0 and pmin < 9500:
                print("【核验成功】 身份: %s，任务圆满结束！" % name_list[match_num])

                # 首次发送类型 4，主控在视觉模式下接收并处理。
                send_vision_data(4, 0, 0, 0)

                # 转入完成模式，后续不再做新的特征比对。
                system_mode = 2
            else:
                print("【核验失败】 不是目标客户，重新扫描。")
                send_vision_data(2, 0, 0, 0)
                verify_wait = 0

    # ----------------------------------------------------
    # 模式 2：完成后持续回报
    # ----------------------------------------------------
    elif system_mode == 2:
        # 每轮重发后等待 500 ms。原程序没有从模式 2 返回模式 0 的分支。
        send_vision_data(4, 0, 0, 0)
        time.sleep_ms(500) # 降低功耗
