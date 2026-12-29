# 嵌入式远程调度机器人

基于 **LicheeRV Nano W、SR5E1E3 与 OpenMV** 的移动机器人项目，采用嵌入式 Linux、MCU 与视觉模块协同的架构。Linux 负责网络接入和远程指令调度，MCU 负责导航、底盘控制和任务执行，OpenMV 负责近场目标引导与离线人脸核验。

<p align="center">
  <img src="docs/robot.png" width="440" alt="机器人硬件平台正面实拍，顶部为 OpenMV 双轴云台，下方为主控与差速底盘">
  <br>
  <em>硬件平台 · 双轴视觉云台、主控与差速移动底盘</em>
</p>

## 系统架构

```text
电脑控制端
    │ TCP 指令 / 状态反馈
    ▼
LicheeRV Nano W · Linux
    ├── robot_gateway       任务调度、状态汇总与串口通信
    └── ble_provisioner     BLE 配网、网络切换与状态回传
           ↕ Unix Domain Socket
    │ UART 二进制协议
    ▼
SR5E1E3 · MCU
    ├── 任务状态机与心跳监测
    ├── GNSS 定位与 IMU 航向估计
    ├── 编码器反馈与轮速 PID 控制
    └── 云台控制与视觉阶段协调
    │ UART 观测数据
    ▼
OpenMV
    └── 红色目标跟踪、距离估算与离线 LBP 比对
```

两个 Linux 进程通过 Unix Domain Socket 协调切网。网关在允许配网进程切换网络前暂停接单，配网结束后结合网络与主控状态恢复调度。

## 核心特性

- **事件驱动网关**　基于非阻塞 Socket 与 `poll()` 事件循环，统一处理 TCP 指令、UART 收发、进程间消息和退出信号。收发队列独立管理，保留部分发送的偏移。
- **BLE 辅助 Wi-Fi 配网**　通过 BlueZ、D-Bus 和 GLib 提供 GATT 服务，接收 Wi-Fi 凭据，执行网络切换、连通性检查和失败回退，并回传 IPv4 与配网结果。
- **Linux 与 MCU 共用协议**　两端引用同一份 C99 编解码源码，包含 CRC-16 校验、帧重同步、会话标识和请求序号，处理分包、粘包与重复请求。
- **任务状态管理**　网关维护同步、空闲、启动、运行、停止和结束六个主状态。发车前检查目标、定位、卫星数、停稳与无故障五项就绪条件。
- **运动与停止控制**　MCU 执行导航、轮速闭环和视觉阶段控制。心跳超时阈值为 1500 ms，停车确认结合电机输出、连续编码器读数与采样时长，任务终态保留供网关查询。

## 任务流程

1. **设备配网**　手机通过 BLE 写入 Wi-Fi 配置，设备回传网络状态与 IPv4 地址。
2. **目标下发**　电脑连接 TCP 网关并发送目标经纬度。网关将请求转换为串口协议帧，下发至 MCU 并回读确认。
3. **导航执行**　收到 `START` 后，MCU 根据定位与航向调整行驶方向，通过编码器反馈控制左右轮速。
4. **视觉引导**　距离目标约 2.5 米时进入视觉阶段，OpenMV 跟踪目标标记，配合双轴云台引导底盘接近。
5. **核验与反馈**　停车后执行离线 LBP 特征比对，核验通过则点亮完成指示灯并回传任务结果。停止指令与通信失联处理贯穿任务执行过程。

## 源码导航

| 模块 | 主要职责 | 入口 |
| --- | --- | --- |
| 任务网关 | TCP 指令、串口通信、心跳与状态汇总 | [网关说明](linux/robot_gateway/README.md) |
| 蓝牙配网 | BLE 凭据写入、切网协调、失败回退与状态回传 | [配网说明](linux/README.md) |
| MCU 控制 | 任务管理、导航、轮速闭环与停车判断 | [主循环](ZFEVB_SR5E1E3_code/src/main.c) · [任务管理](ZFEVB_SR5E1E3_code/src/mission.c) |
| 视觉模块 | 目标跟踪、距离估算与 LBP 比对 | [视觉主程序](openmv核心板程序/main.py) |
| 通信协议 | 共用 C99 帧编解码与 CRC-16 校验 | [协议说明](protocol/README.md) |

## 构建与部署

### Linux 网关

在 Ubuntu 上准备 C/C++ 编译器与 CMake 3.13 或更高版本，从仓库根目录执行以下命令。

```sh
cmake -S linux -B build/linux -DROBOT_BUILD_BLE=OFF
cmake --build build/linux -j2
```

可执行文件输出至 `build/linux/bin/robot_gateway`。

如需同时构建蓝牙配网进程，先安装 `pkg-config` 与 GLib 开发包，再将 `ROBOT_BUILD_BLE` 设为 `ON`。面向 LicheeRV Nano W 部署时，使用 `linux/cmake/riscv64-licheerv-nano.cmake` 工具链交叉编译。SDK 与 sysroot 参数见 [Linux 构建说明](linux/README.md)。

### MCU 固件

应用工程位于 `ZFEVB_SR5E1E3_code/`，依赖 StellarESDK 1.7.0、逐飞科技对应板卡库与板级配置生成的 `src-gen`。Makefile 引用外部 SDK，构建前需配置对应路径。

UART3 用于 Linux 与 MCU 通信，需关闭该串口的调试文本输出，并同步调整驱动中的 `gnss_flag` 声明与定义。接线、串口配置及任务接口见 [MCU 接入说明](ZFEVB_SR5E1E3_code/MCU接入说明.md)。

### OpenMV

使用 OpenMV IDE 将 `openmv核心板程序/main.py` 保存至板端。参考样本存放于 `ZLTech/s1/1.pgm` 至 `20.pgm`，一组样本全部可用时才参与比对。采集脚本见 [tools/收集人脸照片.py](tools/收集人脸照片.py)，个人图像样本由使用者在本地准备。
