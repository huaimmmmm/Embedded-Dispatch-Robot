# robot_gateway 源码阅读顺序

网关采用单线程 poll，同时处理 TCP、UART、进程间通信和退出信号。设备接线与主控逻辑见 [MCU 接入说明](../../ZFEVB_SR5E1E3_code/MCU接入说明.md)。

## 从 STATUS 跟一遍代码

1. main.cc 解析命令行参数并进入 Gateway::Run。
2. Run 创建 TCP、UDS 和退出通知管道，打开 UART 后用 RequestMcuStatus 发送状态请求。
3. 电脑发送 `STATUS\n`。Run 先按换行取出命令，tcp_protocol.cc 检查语法，HandleClientCommand 调用 RequestMcuStatus。
4. RequestMcuStatus 使用顶层 protocol.c 打包，QueueMcuFrame 填会话号并放入 UART 独立发送队列。
5. 下一轮发现队列非空才监听 POLLOUT，SendQueue::Flush 从剩余偏移继续写串口。
6. UART 可读时逐字节交给 robot_parser_feed，完整帧再进入 HandleMcuFrame。
7. 匹配会话和请求号后，ApplyMcuStatus 更新可信状态，SendStatusToClient 放入 TCP 独立发送队列，下一次可写时发给电脑。

## 其他命令

```text
SET_TARGET 10.00000 20.00000
START
STATUS
STOP
PING
```

TCP 为 ASCII 文本加 LF，接受 CRLF。单行上限 160 字节。坐标允许正负号和最多五位小数，按十进制字符精确转为 e5，不接受 NaN、科学计数法或额外参数。发送 SET_TARGET 后先等 ACK，再回读目标坐标一致才标记目标已确认。START 要求 MCU 和 Linux 就绪条件同时满足。

终端会自动收到阶段和结果事件，距离通过 STATUS 主动查询。PING 回复 PONG。电脑连接默认连续 5 秒无输入即判定失联，执行中请求停止。通过 `--pc-timeout-ms` 可修改毫秒数，传 `0` 可关闭静默超时，方便 nc 手动操作。即使关闭静默超时，连接明确断开仍会触发执行中的停止处理，MCU 链路超时也保持独立。后续可以接一个只负责输入、回显和自动 PING 的轻量命令行客户端。

只保留一个控制连接，第二个连接被关闭。输入非法控制字符、超长行或发送队列超过容量时关闭该连接，执行中走同一停止流程。

## 六个主状态

- SYNC_WAIT 用于初始同步、超时及执行情况未知。
- IDLE 表示没有活动任务。READY 另外计算，不增加第七个主状态。
- STARTING 等待开始请求的执行依据。
- RUNNING 跟踪导航、视觉、停车和核验阶段。
- STOPPING 等 MCU 明确确认停车及终态，STOP 的接受应答不能结束任务。
- DONE 保留成功、取消或失败结果，禁止第二次派件，等待整套实验重新上电。

开始应答超时后不自动重发 START。若同一会话的状态确认本车确实在执行，且未发生停止要求，可恢复对该次任务的跟踪。只回空闲不足以说明先前的开始请求未执行，继续保持待核对。取消、失联或网关重启发现已有运动时请求停止。

MCU 终态必须同时证明已停止。SUCCESS 还要求已执行点灯、处于完成阶段且无故障。终态锁存后不会被旧的空闲消息清除。

## 发送与超时

TCP 和 UART 各自拥有一个 SendQueue，独立容量上限为 64 KiB。每轮最多发送 4096 字节，每次读也有处理预算。EAGAIN/EWOULDBLOCK 或 EINTR 返回事件循环，保留偏移。队列空时不监听 POLLOUT。

停止会移除还未开始写出的 START 和 SET_TARGET。部分写出的帧继续保持完整，随后发送 STOP。状态过期或停车超时会移除尚未写出的心跳，撤销保活，给 MCU 的本地看门狗留下生效条件。

单调时钟驱动开发参数，心跳周期 500 ms，状态有效期 1500 ms，指令应答及查询等待 700 ms，停车确认 3000 ms，退出前最多等待 3000 ms。主循环每次 poll 最多等 50 ms，因此定时处理可能再延迟一个循环周期。SIGINT/SIGTERM 仅置位并写非阻塞管道，普通上下文执行停止和清理。

所有参数为当前源码开发值，尚无板端测量结果。串口丢失后每秒尝试重新打开，恢复后先查实际状态。重新打开串口不会自动恢复运动。序号使用到 65535 后停止分配，需结束本次实验。

## 与配网进程交接

沿用 linux/README.md 的 SOCK_SEQPACKET 消息。只有 MCU 新鲜、空闲且停稳，当前无指令、无切网占用时才允许。网关在同一步内设置 switch_lock，再排入 SWITCH_ALLOW。后续 START 和 SET_TARGET 被拒绝。

匹配的 SWITCH_DONE 才能释放该轮占用。回退失败、保存失败或旧备份保留会留下网络待核对标志，继续阻止发车。重复或未知 id 的结束通知可以应答登记，但不会解开另一轮切网锁。许可期间配网进程断开时保留锁及未知标志，等待原轮次结果。普通配网进程断开不会停止正常派件。

UDS 回复也有独立的消息队列，只在有待发包时监听 POLLOUT。套接字权限为 0600，启动时用同路径 .lock 文件排除重复网关实例。配网和网关默认都以 root 启动。

## 构建与运行入口

本轮按要求不执行编译。默认 CMake 构建两个进程。单独构建网关时可关闭 BLE，网关本身不依赖 GLib。

```sh
mkdir -p linux/build/gateway
cd linux/build/gateway
cmake -DROBOT_BUILD_BLE=OFF ../..
cmake --build .
```

Ubuntu/板端运行参数如下。串口名是候选值，接线和板端设备名确认后再使用。

```sh
./bin/robot_gateway --uart /dev/ttyS1 --baud 115200 --port 9000 --uds /run/robot_gateway.sock
```

仅用于手动终端操作时，可在上述命令末尾增加 `--pc-timeout-ms 0`。该选项不影响 UART 心跳及 MCU 本地失联保护的约定。

MCU 源码已把 UART3 用于协议，中断缓冲、统一停止和 DONE 锁存已加入，使用外部驱动库时需屏蔽 UART3 调试文本输出。实物引脚、电平与调试转换器连接仍需核对。原导航控制公式与 OpenMV 算法保留。
