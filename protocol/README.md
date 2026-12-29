# Linux 与 MCU 共用 UART 协议 v1

本目录是线上格式的唯一来源。Linux CMake 和 MCU Makefile 均引用同一份 protocol.c。所有代码使用标准 C99，不访问 UART、不调用操作系统、不分配堆内存。当前 Linux 和 MCU 两端均已写入收发与业务使用方。MCU 接入见 ../ZFEVB_SR5E1E3_code/MCU接入说明.md。实车联调待确认。

## 帧格式

偏移从 0 开始。所有多字节字段均为小端，最大载荷 32 字节，整帧为 13 + N 字节，最长 45 字节。

| 偏移 | 字段 | 长度 |
| --- | --- | --- |
| 0 | 固定 A5 5A | 2 |
| 2 | 版本 01 | 1 |
| 3 | 命令 | 1 |
| 4 | 载荷长度 N | 1 |
| 5 | 请求序号 seq | 2 |
| 7 | 网关会话 session | 4 |
| 11 | 载荷 | N |
| 11 + N | CRC16 | 2 |

CRC 使用 CRC-16/IBM-3740，多项式 0x1021，初值 0xffff，不反射，最终异或 0。校验范围为版本到载荷末尾，不含帧头和 CRC 本身。CRC 也按小端传输。标准输入 ASCII 123456789 的参考值为 0x29b1，此值是协议约定，本轮未执行计算验证。

网关启动时从 /dev/urandom 生成非零 session。请求序号在本进程内从 1 递增到 65535，不回绕复用。MCU 应以 session、命令和 seq 识别重复请求，相同身份但载荷不同必须拒绝。重复 START 只返回原有处理结论。序号耗尽时结束实验并重启整套系统。

所有 pack 函数先填写命令、seq、载荷并把结构清零。调用者随后填写 frame.session，再调用 robot_frame_encode。MCU 回包也应设置 session，值取自请求。不要直接发送 RobotFrame、RobotStatus 或 RobotTarget 的内存。

```c
RobotTarget target = {1000000, 2000000};
RobotFrame frame;
uint8_t bytes[ROBOT_FRAME_MAX];
if (robot_pack_target(&frame, 2, &target)) {
    frame.session = 9;
    size_t size = robot_frame_encode(&frame, bytes, sizeof(bytes));
    /* 由本机串口发送队列继续发送 bytes[0..size)。 */
    (void)size;
}
```

## 命令和载荷

以下命令值均为十六进制。QUERY 和 HEARTBEAT 直接回复相应快照，不另发 ACK。

| 命令 | 值 | 载荷 |
| --- | --- | --- |
| SET_TARGET | 01 | lat_e5 int32 + lon_e5 int32，共 8 字节 |
| START | 02 | 无 |
| STOP | 03 | 停止原因 uint8，共 1 字节 |
| QUERY | 04 | 无 |
| HEARTBEAT | 05 | 无 |
| ACK | 81 | 原命令、accepted、reason、stage，各 1 字节 |
| STATUS | 82 | 完整快照，共 22 字节 |
| STAGE_EVENT | 83 | 完整快照，共 22 字节 |
| RESULT | 84 | 完整快照，共 22 字节 |
| HEARTBEAT_ACK | 85 | 完整快照，共 22 字节 |

ACK.accepted 中 1 表示接受，0 表示拒绝。START 应在 MCU 完成状态登记和导航初始化后才返回接受。STOP 的 ACK 只表示开始处理，停止完成还要回报终态快照。

QUERY 的 STATUS 和 HEARTBEAT_ACK 回显请求 seq。主动事件和主动结果使用 MCU 独立递增的 seq，共用同一计数源，顺序发送。快照应在发送前采集，不能让旧快照排在新阶段之后覆盖状态。重复结果事件使用新的发送序号，最终结果仍保持不变。

## 状态快照的 22 字节

| 载荷偏移 | 字段 | 类型与单位 |
| --- | --- | --- |
| 0 | boot_id | uint32，MCU 每次启动改变且非零 |
| 4 | stage | uint8 |
| 5 | ready_mask | uint8 |
| 6 | satellites | uint8，参与定位卫星数 |
| 7 | flags | uint8 |
| 8 | distance_dm | uint16，0.1 m |
| 10 | visual_cm | uint16，1 cm |
| 12 | fault | uint8 |
| 13 | outcome | uint8 |
| 14 | lat_e5 | int32，目标纬度乘 100000 |
| 18 | lon_e5 | int32，目标经度乘 100000 |

纬度范围为 ±9000000，经度范围为 ±18000000。distance_dm 和 visual_cm 的 65535 表示无效，65534 为最大可表达值。超范围测量回报无效，禁止整数回绕。未设置目标时 TARGET 位为 0，坐标不作为可用目标。坐标系必须与 GNSS 输出一致。

ready_mask 的 bit0 到 bit4 依次代表目标有效、定位有效、卫星数达标、已停稳和无故障，全部满足为 0x1f。flags 的 bit0 表示停稳，bit1 表示本单已执行点灯，bit2 表示本单已结束，其他位保留为 0。最终可发车还需 Linux 确认当前空闲、状态新鲜、无切网许可或未决指令，并已回读本次目标。

阶段码使用十进制 0 空闲、1 导航、2 视觉搜索、3 视觉接近、4 停车确认、5 核验中、6 完成、7 停止中、8 故障、9 示教。

故障码使用十进制 0 正常、1 定位、2 视觉、3 堵转、4 编码器、5 链路、6 停车超时、7 内部故障。

结果码使用十进制 0 未定、1 成功、2 取消、3 失败。拒绝原因使用十进制 0 无错误、1 忙、2 未就绪、3 坐标错误、4 阶段不允许、5 已结束、6 请求冲突、7 载荷错误。

STOP 原因使用十进制 1 用户、2 电脑失联、3 网关退出、4 UART 链路失效、5 设备故障。完整枚举名称见 protocol.h。

## MCU 后续接入时必须遵守的业务约定

1. 收到新的会话 QUERY 时回显该 session，并报告实际状态。若 MCU 原本在运动而管理会话改变，应先撤销旧任务运动许可，保持停止要求。会话改变不能重新发车。
2. 只有停稳、空闲、无故障且本次尚未结束时接受 SET_TARGET，写入原 target_lat、target_lon 后置目标有效。目标仅保存在内存。
3. START 再检查定位、卫星数大于 4、目标、停稳和本地故障。接受后登记任务，再回复 ACK。启动应答丢失时 Linux 只查状态，不重发新 START。
4. STOP 撤销导航和视觉输出，清理残留运动目标，并在底盘最终输出处持续执行停止要求。完成停车确认后锁存取消或失败，发送带终态位的快照。即使处于空闲或启动应答未定，也要能接受停止要求并隔离迟到 START。
5. 首个有效核验通过后，实际执行点灯，再锁存 SUCCESS。成功快照须包含 COMPLETED、终态、停稳及已执行点灯。后续灯熄灭不能清掉历史点灯位和最终结果。
6. 只执行上电后一次任务，结束后拒绝新 START。原 OpenMV 持续发送类型 4 只应触发一次完成动作。
7. MCU 独立监测当前会话内的新 HEARTBEAT，暂以 1500 ms 为开发配置。QUERY 不能续期运动许可。最终阈值需结合板端运行与制动要求确认。
8. boot_id 目前由 50 次 IMU 原始样本和 DWT 计数混洗后取非零值。此样机实现不能保证每次启动唯一。严格重启识别需要后续替换为持久启动计数或经确认的随机源，不能宣称碰撞风险已消除。

接收端使用 RobotParser 逐字节输入，支持半包、连续帧及坏帧后重新寻找帧头。Linux 另外设置 250 ms 半帧间隔上限。接收中断和主循环的缓冲区同步由 MCU 接入层负责。
