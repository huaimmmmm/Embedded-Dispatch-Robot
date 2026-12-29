# 智能无人配送小车

这台小车面向室外末端配送。它用 GNSS 和惯性传感器接近目标区域，再由云台上的 OpenMV 寻找红色标记、引导底盘靠近，停车后进行离线人脸比对。

<p align="center">
  <img src="docs/robot.png" width="440" alt="比赛样车正面实拍，顶部为 OpenMV 与双轴云台，下方为主控和双轮底盘">
  <br>
  <em>比赛样车实拍 · OpenMV 双轴云台与双轮底盘</em>
</p>

## 从样车到远程派件

比赛版完成了实体样车搭建。实车调试中，OpenMV 核验通过后，主控锁止底盘并点亮蓝灯。

本仓库整理样车代码与远程派件扩展。网络接入由荔枝派 Linux 处理，运动控制交给 SR5E1E3，视觉处理运行在 OpenMV。远程派件扩展已完成 Linux 原生构建与 TCP 指令收发，涵盖状态查询和主控离线时拒绝发车。

## 一次任务如何执行

1. **接单**　电脑通过 TCP 下发目标坐标。Linux 网关查询主控状态，检查是否允许发车。
2. **导航**　主控读取定位、航向和编码器数据，调节左右轮速度。距离目标约 2.5 米时切换到视觉引导。
3. **靠近与核验**　OpenMV 回传目标偏差和距离，主控调整云台和底盘。停车后在板端比对参考样本。
4. **结束**　主控记录任务结果。收到停止指令后，先撤销电机输出，再根据连续编码器读数确认停稳。网关查询状态时仍可获得结果。

## 源码入口

| 模块 | 硬件与职责 | 入口 |
| --- | --- | --- |
| 任务网关 | LicheeRV Nano W，TCP 指令、UART 通信和心跳 | [网关](linux/robot_gateway/README.md) |
| 蓝牙配网 | BlueZ 与 GLib，手机下发 Wi-Fi 配置，切网前向网关申请许可 | [配网](linux/README.md) |
| 运动控制 | SR5E1E3，任务状态、轮速闭环、导航及停车判断 | [主循环](ZFEVB_SR5E1E3_code/src/main.c) · [任务管理](ZFEVB_SR5E1E3_code/src/mission.c) |
| 视觉 | OpenMV，目标跟踪、距离估算与 LBP 特征比对 | [视觉程序](openmv核心板程序/main.py) |
| 通信协议 | Linux 和 MCU 共用的 C99 编解码实现 | [帧格式与命令](protocol/README.md) |

## 构建与硬件准备

在 Ubuntu 上安装 C/C++ 编译器和 CMake 3.13 或更高版本后，可在仓库根目录单独构建网关。

```sh
cmake -S linux -B build/linux -DROBOT_BUILD_BLE=OFF
cmake --build build/linux -j2
```

网关输出在 `build/linux/bin/robot_gateway`。同时构建配网服务需安装 pkg-config 和 GLib 开发包，并把 `ROBOT_BUILD_BLE` 设为 `ON`。荔枝派需要使用对应工具链交叉编译，详见[构建说明](linux/README.md)。

- **主控**　此处提供应用源码和 Makefile。请自行准备 StellarESDK 1.7.0、逐飞科技对应板卡库及板级配置生成的 `src-gen`。原工程将 UART3 留给协议通信，禁用该串口的调试文本，并在 GNSS 驱动中把 `gnss_flag` 的声明和定义均设为 `volatile`。详见 [MCU 接入说明](ZFEVB_SR5E1E3_code/MCU接入说明.md)。
- **视觉**　不随仓库分发人脸照片。板端参考样本保存在 `ZLTech/s1/1.pgm` 至 `20.pgm`，需经本人同意在本地采集。发布稿要求一组样本全部可用才参与比对。
- **调试**　仅在受控环境和隔离网络中调试。先确认串口接线、停车逻辑与急停功能，避免在公共道路上运行。
