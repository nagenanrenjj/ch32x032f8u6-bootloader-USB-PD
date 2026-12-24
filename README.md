# CH32X032F8U6 USB-PD Sink 诱骗器与串口 Bootloader

基于 WCH CH32X035 系列（WeAct CH32X035 CoreBoard / CH32X032F8U6）的 USB-PD Sink 诱骗器固件，包含：

- 串口 Bootloader：通过 UART 升级 APP 固件（带 CRC32 校验）
- USB-PD Sink Trigger：固定 PDO、PPS、小米 MIPPS 私有协议诱骗
- 串口命令行交互控制
- 默认输出 5V，PB12 指示输出是否高于 5V
- 当前电压 `lock` / `unlock`，锁定后掉电重启自动恢复该电压

---

## 功能特性

- **USB PD 3.0 Sink**
  - 解析 Source Capabilities，最多 7 个 PDO
  - 支持固定电压 PDO 与 PPS APDO
  - PPS/MIPPS 契约每 2 秒自动重发 Request 保活，避免 Source 超时 Hard Reset
- **小米 MIPPS 私有快充协议**
  - 首次契约建立后自动执行：`DR_SWAP` → `Discover Identity` / `Discover SVIDs` → 校验小米 VID `0x2717` → 7 条 Unstructured VDM 挑战 → `GET_SRC_CAP`
  - 握手后充电器会额外返回小米 MIPPS PPS APDO（例如 67W 充电器返回 3 组：3.6–10V/6.2A、3.6–11V/6.1A、3.6–20V/3.25A）
  - 支持串口 `mipps` 手动重跑握手
- **串口命令行**
  - 115200 8N1，支持行编辑与回显，命令大小写不敏感
  - 可查询状态/能力、请求固定/PPS 电压、软/硬复位
- **电压锁定**
  - `lock` 将当前生效电压（固定档或 PPS/MIPPS 档）保存至 Flash
  - 锁定后上电/重连会自动请求锁定电压
  - 锁定期间禁止 `req` / `v` / `pps` / `auto` 改压命令，`unlock` 清除锁定
- **状态指示**
  - 默认请求 5V
  - PB12 LED 仅在已协商输出高于 5V 时点亮，5V 及未连接时熄灭（不再心跳闪烁）
- **串口 Bootloader**
  - 上电等待 20 秒；超时且 APP 校验有效则自动跳转 APP
  - 支持 PING / ERASE / WRITE / FINISH / GO / RESET

---

## 硬件连接

- 开发板：WeAct CH32X035 CoreBoard（CH32X032F8U6，RISC-V，48MHz）
- USB-C：CC1 = PC14，CC2 = PC15；CC 需要 5.1kΩ Rd 下拉（测试板为外接）
- 串口：USART2，TX = PA2，RX = PA3，经板载 CH340 转 USB，115200 8N1
- 指示灯：PB12，高电平点亮
- 板子由充电器 VBUS 经 LDO 供电，因此 PD Hard Reset 或拔插 USB-C 会导致 MCU 重启并重新进入 Bootloader 等待流程

---

## 目录结构

```text
boards/ch32x032f8u6.json    PlatformIO 板级配置
include/
  boot_config.h             Flash 分区、Bootloader 参数
  boot_protocol.h           串口升级协议与 CRC 实现
  pd_sink.h                 PD Sink 对外接口
  app_boot.h                APP 跳回 Bootloader 接口
  uart.h / mode_switch.h    串口与特权级切换
src/
  bootloader/main.c         Bootloader 主流程与命令处理
  bootloader/proto.c/.h     串口帧编解码
  bootloader/flash.c/.h     Flash 擦写、元数据与 APP 校验
  app/main.c                APP 入口、串口命令行、LED 控制
  app/pd_sink.c             USB-PD Sink、PPS、MIPPS、锁定逻辑
  app/app_boot.c            APP 检测 CH32_BOOT 并跳回 Bootloader
  common/uart.c             串口驱动（USART2）
  common/privilege_switch.S 特权级模式切换
tools/ch32_upload.py        PC 端串口升级脚本
platformio.ini              PlatformIO 工程配置
```

---

## Flash 分区

芯片代码地址从 `0x00000000` 映射，Flash 控制器别名地址从 `0x08000000` 开始。本项目按 62KB Flash 规划：

| 区域 | 代码地址 | 别名地址 | 大小 | 说明 |
| --- | --- | --- | --- | --- |
| Bootloader | `0x00000000`–`0x00002FFF` | `0x08000000` 起 | 12KB | 串口升级程序 |
| 锁定配置页 | `0x00002F00`–`0x00002FFF` | `0x08002F00` | 256B | 位于 Bootloader 保留区最后一页，保存 `lock` 信息；APP 升级不会覆盖 |
| APP | `0x00003000`–`0x0000F6FF` | `0x08003000` 起 | 最大 50,944B | 业务固件 |
| APP 元数据页 | `0x0000F700`–`0x0000F7FF` | `0x0800F700` | 256B | Bootloader 写入固件大小与 CRC32 |

> 注意：锁定配置页位于 `0x2F00`，当前 Bootloader 约 8.5KB。若后续 Bootloader 体积增长到超过 `0x2F00`，需要调整锁定页地址。

---

## 编译

需要 PlatformIO（`ch32v` 平台与 WCH noneos-sdk 由 PlatformIO 管理）。

```bash
# 编译 Bootloader
pio run -e bootloader

# 编译 APP
pio run -e app
```

输出文件：

- `.pio/build/bootloader/firmware.bin`
- `.pio/build/app/firmware.bin`

如果终端找不到 `pio`，可使用 PlatformIO 虚拟环境中的路径：

```bash
~/.platformio/penv/bin/pio run -e app
```

---

## 烧录与固件升级

### 首次烧录 Bootloader

Bootloader 位于 `0x00000000`，首次需要通过 WCH-Link / ISP 等方式烧录 `.pio/build/bootloader/firmware.bin`。

### 通过串口升级 APP

依赖 Python 3 与 `pyserial`：

```bash
python3 -m pip install pyserial
```

APP 运行时收到原始字符串 `CH32_BOOT` 会自动关闭 PD 与串口并跳回 Bootloader。升级命令：

```bash
python3 tools/ch32_upload.py /dev/ttyUSB0 .pio/build/app/firmware.bin --enter-timeout 5
```

可选参数：

- `-b / --baud`：波特率，默认 115200
- `--enter-timeout`：等待 Bootloader 响应的秒数，默认 3
- `--no-go`：升级完成后不自动跳转 APP

升级完成后 Bootloader 会校验 CRC32，并写入 APP 元数据页；`GO` 命令跳转到 APP。

> 若提示串口被占用，请先关闭 cutecom / minicom / 串口监视器等占用 `/dev/ttyUSB0` 的软件。

### 串口升级协议

帧格式：

```text
AA 55 | CMD | LEN_LO LEN_HI | PAYLOAD[LEN] | CRC16_LO CRC16_HI
```

- `CRC16`：CRC-16/CCITT-FALSE，计算范围为 `CMD + LEN + PAYLOAD`
- 设备响应命令为 `CMD | 0x80`，`payload[0]` 为状态码（`0x00` 成功）
- 命令：`PING(0x01)`、`ERASE(0x02)`、`WRITE(0x03)`、`FINISH(0x04)`、`GO(0x05)`、`RESET(0x06)`
- `WRITE` 每次写入一页 256 字节；`FINISH` 携带固件长度与 CRC32
- 上电后 Bootloader 等待 20 秒；超时且 APP 校验通过则自动运行 APP

---

## 串口命令行

串口参数：115200 8N1。以回车/换行结束命令，支持退格，命令不区分大小写。

| 命令 | 说明 |
| --- | --- |
| `help` / `?` | 显示命令列表 |
| `status` | 显示连接状态、CC、当前状态、生效 PDO、MIPPS、锁定状态与能力统计 |
| `caps` | 打印 Source 当前全部 PDO（MIPPS 握手后包含私有 PPS 档） |
| `req <1..7>` / `pdo <1..7>` | 请求指定序号 PDO（固定档或 PPS 最大电压/最大电流） |
| `v <mV>` / `mv <mV>` / `voltage <mV>` | 请求电压：优先精确固定档，再 PPS，再最近固定/PPS 档 |
| `pps <mV> [mA]` | 请求 PPS/MIPPS 档，20mV 步进；不指定电流则使用最大电流 |
| `mipps` | 手动重新执行小米 MIPPS 私有协议握手 |
| `lock` | 锁定当前生效电压，保存到 Flash，重启后自动恢复 |
| `unlock` | 清除锁定；下次上电恢复默认 5V |
| `auto [on\|off]` | 默认关闭（上电请求最低固定档 5V）；`auto on` 时上电自动请求最高固定档 |
| `reset` | 发送 PD Soft Reset 并重新协商 |
| `hrst` | 发送 PD Hard Reset；VBUS 会掉电导致 MCU 重启进入 Bootloader |
| `CH32_BOOT` | 原始字符序列，APP 收到后跳回 Bootloader（用于串口升级） |

### 使用示例

```text
caps
v 9000
pps 11000 6100
lock
status
```

锁定后 `status` 会显示类似：

```text
[PD] active: PDO[6] PPS 11000mV 6100mA
[PD] MIPPS: applied
[PD] lock: on (PPS 11000mV 6100mA)
```

此时 `v` / `req` / `pps` / `auto` 会被拒绝并提示 `[PD] locked, send unlock first`。执行 `unlock` 后即可继续修改电压；下次上电默认回到 5V。

### 锁定恢复逻辑

- `lock` 保存当前 `active`（已收到 PS_RDY）的电压、电流及是否为 PPS 到 Flash 配置页
- 上电或重新连接后，每次收到 Source Capabilities 都会尝试按锁定电压匹配：
  - 固定档：按电压精确匹配固定 PDO 后请求
  - PPS/MIPPS 档：在 PPS APDO 中查找覆盖该精确电压的档位后请求
- 若锁定的是 MIPPS PPS 档，上电初期充电器还未开放 MIPPS 档位时先保持 5V，MIPPS 握手完成并收到新的 Source Capabilities 后自动切换到锁定电压

---

## PD/MIPPS 行为说明

1. 上电连接充电器后进入 PD 协商，默认请求最低固定档（5V）。
2. 首次收到 PS_RDY 后自动执行 MIPPS 握手（每次连接执行一次）：
   - 发送 `DR_SWAP`，接受后本机数据角色变为 DFP
   - 发送 Structured VDM `Discover Identity` 与 `Discover SVIDs`
   - 检查返回的 SVID 列表是否包含小米 USB VID `0x2717`
   - 依次发送 7 条小米私有 Unstructured VDM
   - 发送 `GET_SRC_CAP` 获取握手后新增的 MIPPS PPS PDO
3. 握手成功后 `caps` 会显示新增的 PPS 档位，可用 `pps` / `req` / `v` 请求。
4. 处于 PPS/MIPPS 契约时，固件每 2 秒自动静默重发当前 Request 保活；日志输出会等待 PD 事务空闲后再打印，避免慢速串口阻塞协议时序。
5. MIPPS 握手任意步骤失败或超时会回到普通 PD 流程，不影响固定档和普通 PPS 使用；可发送 `mipps` 重试。

---

## 限制与注意事项

- 当前仅实现 SPR Fixed 与 PPS/MIPPS，不支持 PD 3.1 EPR / AVS。
- 最多解析 7 个 PDO（SPR Source Capabilities 上限）。
- MIPPS 协议为小米充电器私有协议，仅对应支持的充电器有效；不同功率型号可能返回不同的 MIPPS PPS 档位。
- 板子由充电器 VBUS 供电，`hrst` 或拔插充电器会导致 MCU 重启并进入 Bootloader 的 20 秒等待流程。
- 锁定配置保存在 Bootloader 保留区 `0x2F00` 页；升级 APP 不会覆盖，但请勿让 Bootloader 体积超过该页。
- 串口日志在 `115200` 下较慢，代码中通过事件队列将输出推迟到 PD 事务空闲时执行，修改时请保留这一约束。
