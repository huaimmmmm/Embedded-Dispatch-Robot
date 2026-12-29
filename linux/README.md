# Linux 配网工程

配网服务运行在 LicheeRV Nano W 上。阅读时先打开 ble_provisioner/ble_wifi_autostart.c，再沿 StartWifiProvisioningTask → Worker → RunService 查看调用关系。

当前已有配网进程与任务网关源码，包括 UDS 双向接口、TCP 文本命令和 UART 协议。网关阅读入口见 [robot_gateway/README.md](robot_gateway/README.md)，共用线上格式见 [../protocol/README.md](../protocol/README.md)。MCU 新 UART 与单次任务业务已写入源码，整车联调待确认。网关未启动或未取得可信的 MCU 空闲状态时，真实配网被拒绝，BLE 状态读取仍可用。

## 文件职责

- `ble_provisioner/ble_wifi_autostart.c` 管理进程入口和退出信号。
- `wifi_provisioning_task.cc` 创建一个工作线程，持有独立 GLib 上下文并驱动 BLE、配网状态和 UDS。主线程等待退出。
- `ble_wifi_service.cc` 沿用原有 BlueZ 对象注册、凭据写入、断连处理与服务注销。
- `ble_wifi_status.cc` 为新状态特征实现 ReadValue、Notify 和状态文本。
- `wifi_provisioning.cc` 沿用原有配置保存、切网验证及回退，增加写真实配置前的授权阶段。
- `board_wifi_backend.cc` 保留配置文件和 S30wifi 子进程操作。
- `common/gateway_client.cc` 是非阻塞 UDS 客户端。
- `common/network_snapshot.cc` 读取 wlan0 当前 IPv4 和关联 SSID。
- `common/logger.cc` 复用四级日志。
- `cmake/` 保留原交叉工具链和所需 GLib 依赖导入，移除 TFLite 导入函数。
- `scripts/S98ble_wifi` 启动 `/root/ble_provisioner --auto`。沿用原 PID 和独占锁，避免旧服务与新服务同时占用蓝牙。

## 配网流程

1. 进程入口创建工作线程，工作线程注册原有 NanoSecure 服务。
2. 主循环每约 20 ms 调用 BLE Pump、GatewayClient::ProcessEvents 和 WifiProvisioning::Tick。
3. 手机分两次向凭据特征写入 `SSID=...` 与 `PASS=...`，原字段校验规则继续保留。
4. 字段收齐后进入 Authorizing。GatewayClient 发送 SWITCH_REQUEST，状态机等待许可，尚未写真实配置。
5. 收到本次允许回复才执行 SaveCredentials，继续沿用备份、延迟重启、检查目标网络和失败回退。
6. 拒绝、连接不存在、连接断开或 1500 ms 超时均结束本轮申请，擦除暂存密码，保留旧配置。手机的写入 ACK 表示字段已接收，最终结果看状态特征。
7. 成功、失败或取消后，发送本轮结束通知。等待网关确认后才允许下一次配网。授权期间 UDS 失联会撤销许可，已经开始的切网沿原有流程取消或回退。

原有 WIFI_PREVIEW 只写预览文件，无需许可。WIFI_APPLY 和 WIFI_AUTO 写真实配置前都需要许可。正式启动脚本使用 WIFI_AUTO。

## 手机操作

广播名继续为 `NanoSecure`。服务 UUID 继续以 `abcdef0` 结束。

- `12345678-1234-5678-1234-56789abcdef1` 保留 encrypt-write，专门写入凭据。
- `12345678-1234-5678-1234-56789abcdef2` 新增 read 和 notify，供手机读取网络及配网状态，不包含密码。

在 nRF Connect 中先订阅状态特征，再写两项凭据。Notify 采用短文本，每条不超过 20 字节，兼容默认 ATT MTU。

```text
IP=192.168.1.42
STATE=9
RESULT=8,0
ERR=GATEWAY_TIMEOUT
```

STATE 使用原状态编号，9 为新增的 Authorizing。RESULT 以“结果码,恢复码”表示，8 为新增的 gateway_denied，其他编号沿用 wifi_provisioning_task.h。一次结果发生后即便与前一轮相同，也会按结果修订号再次通知。

读取同一特征可获得完整快照。例如下列文本中的 SSID_HEX 用十六进制表示实际 SSID 字节，避免中文、分隔符和控制字符影响解析。

```text
state=WaitingForCredentials;ip=192.168.1.42;ssid_hex=526f626f745f57694669;result=0;recovery=0;gateway=OK
```

ReadValue 支持 offset，便于 BlueZ 分段读取。属性 Value 保存最近一条短通知，ReadValue 返回完整快照。完整 SSID 通过读取获取，通知单独回传 IPv4、配网状态与结果。手机未订阅时仍可主动读取。

网络快照约每秒刷新，配网结束时立即再读一次。SSID 通过 Wireless Extensions 的只读 ioctl 获取，驱动不支持时显式显示 `ssid_hex=-`，不把配置中的目标名称当作实际关联结果。配网成功判定仍沿用原后端的 wpa_cli 关联核验和 IPv4 检查。取得局域网地址不要求能访问互联网。

## UDS 接口与已加入的网关实现

使用 `AF_UNIX / SOCK_SEQPACKET`，默认路径 `/run/robot_gateway.sock`。通过环境变量 ROBOT_GATEWAY_SOCKET 可修改路径。每条短文本对应一个数据包，禁止附加换行，单包上限 511 字节。

```text
配网 → 网关   SWITCH_REQUEST <id>
网关 → 配网   SWITCH_ALLOW <id>
网关 → 配网   SWITCH_BUSY <id>
配网 → 网关   NET_UPDATED <ipv4或->
配网 → 网关   SWITCH_DONE <id> <result> <recovery>
网关 → 配网   SWITCH_DONE_ACK <id>
```

id 由进程号、单调时钟毫秒和配网轮次组成。网关必须在同一事件处理步骤内检查空闲、暂停接单，再回复允许。重复申请不得创建第二份许可。忙碌、状态未知或其他轮次仍占用时拒绝。

许可检查在现有 20 ms 循环内推进，所有收发使用非阻塞 socket，poll 的等待参数为 0。1500 ms 截止时间由单调时钟驱动。ENOENT、ECONNREFUSED、超时和异常回复均不能放行。只接收当前 id 的回复，迟到的许可不再执行。

明确收到匹配的 SWITCH_BUSY 时，本轮直接结束，不发送 SWITCH_DONE。已允许或回复超时、断线而无法确定的轮次仍发送结束通知。结束通知每秒重发，直到收到匹配的 SWITCH_DONE_ACK。网关应答表示已经登记该轮结果。若仍有未解决的回退失败、旧备份保留或网络状态异常，应继续保留禁止接单的理由。不能见到结束消息就无条件恢复就绪。NET_UPDATED 只表示当前 IPv4 快照。

连接在申请、许可或切网期间断开时，网关应保留待核对状态。超时后迟到的允许也需要由匹配的结束通知释放。重新建立连接后，客户端可重发同一结束通知，网关应幂等登记和应答。网关启动时要先核对 MCU 和网络，再决定能否解除未知状态。进程退出时，仅有未确认结束消息才限时等待，确认收到后立即结束等待。

## 构建入口

沿用 CMake 3.10、C99 和 C++17。依赖 GLib/GIO/GObject、线程库，交叉构建沿用原子库。BlueZ 是运行时系统服务，程序通过 GIO 的 D-Bus 接口与它通信。无需 TFLite、VAD、ASR、LLM、libcurl、OpenSSL 或 XML 配置库。

Ubuntu 原生构建可以在项目根目录执行以下命令。需要本机已有 C/C++ 编译器、CMake、pkg-config 和 GLib 开发包。

```sh
mkdir -p linux/build/native
cd linux/build/native
cmake ../..
cmake --build .
```

使用原有 RISC-V 工具链时，先从项目根目录进入独立的构建目录。

```sh
mkdir -p linux/build/riscv
cd linux/build/riscv
cmake -DCMAKE_TOOLCHAIN_FILE=../../cmake/riscv64-licheerv-nano.cmake ../..
cmake --build .
```

工具链保留 VOICE_SDK_ROOT、VOICE_TARGET_SYSROOT、VOICE_C_COMPILER 和 VOICE_CXX_COMPILER 参数，方便继续使用既有 Ubuntu SDK 路径。两个程序输出到构建目录 bin/，三类静态库输出到 lib/。关闭 ROBOT_BUILD_BLE 时仅构建网关及其所需库。部署时仍按启动脚本把 bin/ble_provisioner 安装到 /root/ble_provisioner。

`S30wifi` 属于板端系统现有脚本，本目录没有复制或重写它。历史网络连接和基础重连仍由板端脚本及 wpa_supplicant 管理。提取版本没有新增另一套无线驱动或独立重连服务。
