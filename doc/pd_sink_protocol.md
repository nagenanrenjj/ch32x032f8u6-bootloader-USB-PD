# USB PD Sink 协议栈技术解析

本文解析 [src/app/pd_sink.c](../src/app/pd_sink.c) 的 PD Sink 实现：CH32X035 USBPD 外设的用法、消息收发时序、状态机、以及调试中实际踩过的坑。

---

## 1. 硬件层：CH32X035 USBPD 外设

### 1.1 引脚与 PHY

- CC1 = PC14，CC2 = PC15，复用为 USBPD PHY（`AFIO->CTLR |= USBPD_IN_HVT | USBPD_PHY_V33`）
- 外设内置 BMC 编解码器，固件不直接操作线电平，只与寄存器交互

关键寄存器/位：

| 名称 | 作用 |
| --- | --- |
| `CONFIG.CC_SEL` | 选择当前监听哪根 CC 线 |
| `PORT_CCx.CC_CMP_*` | Rp 检测比较阈值（0.22V/0.66V 档等） |
| `PORT_CCx.CC_PD` | CC 下拉（板子外接 5.1kΩ Rd，软件下拉仅检测用） |
| `PORT_CCx.CC_LVE` | 发送时低电压驱动使能 |
| `BMC_CLK_CNT` | BMC 位时钟（TX=80-1, RX=120-1 @48MHz） |
| `TX_SEL` | 帧序号（SOP0/SOP1/Hard Reset 等） |
| `DMA` / `BMC_TX_SZ` | 收/发缓冲地址与长度 |
| `STATUS.BMC_AUX` | 收到的帧类型（SOP0/SOP1/HRST/CRST） |

### 1.2 收发状态切换

外设同一时刻只能收或发，收发切换靠固定序列：

```c
pd_rx_mode():                          /* 进入接收 */
    PD_ALL_CLR 脉冲清状态
    IE_RX_ACT | IE_RX_RESET | PD_DMA_EN
    DMA = pd_rx_buf
    CONTROL &= ~PD_TX_EN
    BMC_CLK_CNT = RX 时钟
    CONTROL |= BMC_START

pd_phy_send_pack(mode=1, buf, len, sop):   /* 发送并等完成 */
    选中 CC 置 CC_LVE
    BMC_CLK_CNT = TX 时钟; TX_SEL = sop
    DMA = buf; BMC_TX_SZ = len
    PD_TX_EN | BMC_START
    死等 IF_TX_END（在 4 次重试循环里）
    完成后回到 pd_rx_mode()
```

发送是**阻塞**的（死等 IF_TX_END），这是 WCH 例程的风格；好处是时序确定，坏处是单帧 ~1ms，不能在高速中断里乱用。

---

## 2. 消息层

### 2.1 消息头（16bit，小端存于缓冲前 2 字节）

```text
15    14..12  11..9   8      7      6..5    4..0
Ext   NumDO   MsgID   PRRole SpecRev PDRole  MsgType
```

- `MsgType`：控制消息（NumDO=0）如 ACCEPT=0x03、PS_RDY=0x06、SoftRST=0x0D；数据消息（NumDO>0）如 SrcCap=0x01、Request=0x02、Vendor=0x0F
- `SpecRev`：必须在发出的消息里镜像对方版本（PD2.0=0x40 档 / PD3.0=0x80 档）
- `MsgID`：**每方向独立 0..7 循环**，同一条消息重发不递增，新消息 +1
- `PRRole/PDRole`：电源/数据角色，GoodCRC 里必须正确回填

### 2.2 GoodCRC 自动应答（中断内抢答）

PD 规定收到消息后必须在 **~195µs（tReceiverResponse）** 内回 GoodCRC，轮询主循环根本来不及，所以放在 USBPD 中断里：

```c
void USBPD_IRQHandler(void)
{
    if (IF_RX_ACT) {
        if (SOP0 && BMC_BYTE_CNT >= 6 && 不是GoodCRC本身) {
            Delay_Us(30);                       /* 等 BMC 收尾 */
            pd_ack_buf[0] = 0x01 | (rx[0] & 0xC0) | (PDRole ? 0x20 : 0);
            pd_ack_buf[1] = (rx[1] & 0x0E) | PRRole;
            pd_phy_send_pack(0, pd_ack_buf, 2, UPD_SOP0);  /* mode=0 不等完成 */
        }
    }
    if (IF_TX_END) { ...置 Msg_Recvd, 交主循环解析... }
    if (IF_RX_RESET) { ...对端 Hard Reset... }
}
```

两个细节：

1. **SpecRev 镜像**：`rx[0] & 0xC0` 把收到消息的版本位原样带回 GoodCRC。实测 PD3.0 严格的充电器（小米 67W）对版本位不匹配的 GoodCRC 直接无视，然后 Hard Reset。
2. **MIPPS 握手期间 PDRole 位**：DR_SWAP 接受后本机变 DFP，GoodCRC 的 bit5 必须跟着置 1，否则握手 VDM 全部超时（这也是踩过才补的）。

### 2.3 发送与 GoodCRC 等待

`pd_send_handle()` 发完后轮询等对端 GoodCRC（最多 4 次重试 × 250×3µs）：

```c
while (--trycnt) {
    pd_phy_send_pack(0x01, pd_tx_buf, len+2, UPD_SOP0);
    for (cnt=250; --cnt;) {
        if (IF_RX_ACT && BMC_BYTE_CNT==6 && rx[0]&0x1F==GOODCRC) {
            pd_ctl.Msg_ID += 2;    /* 注意：按 2 步进 */
            break;
        }
        Delay_Us(3);
    }
    if (cnt) break;
}
```

`Msg_ID += 2` 是 WCH 例程的记法：寄存器值其实是 `MsgID << 1`，`+=2` 等价于 MsgID+1。这也是后面 MessageID 坑的根源之一。

---

## 3. PDO/RDO 编码

### 3.1 Source Capabilities 解析（pd_parse_src_cap）

固定 PDO（bits31:30 = 00）：

```text
电压 = bits19:10 × 50mV      电流 = bits9:0 × 10mA
```

PPS APDO（bits31:30 = 11, bits29:28 = 00）——**位段容易记反，以下是抓包确认过的正确布局**：

```text
最大电压 = bits24:17 × 100mV（8bit）
最小电压 = bits16:8  × 100mV（9bit）
最大电流 = bits7:0   × 50mA（8bit）
```

例：`0xC0DC323C` → PPS 5.0–11.0V / 3.0A。

### 3.2 请求 RDO

固定档：

```text
rdo = (pos << 28) | (cur << 10) | cur        /* 工作电流=最大电流=档位电流 */
```

PPS 档（已实测工作）：

```text
v20 = (mv + 10) / 20          /* 电压 11bit @20mV，bits19:9 */
c50 = (ma + 25) / 50          /* 电流 7bit @50mA，bits6:0   */
rdo = (pos << 28) | (v20 << 9) | c50
```

注意电流字段只有 7bit（127×50mA=6.35A 封顶），超限要 clamp。

---

## 4. 状态机

以 WCH 例程的 `CC_STATUS` 为骨架，扩展了自定义状态（40+）给 MIPPS 用：

```text
STA_IDLE ──CC检测到源──> STA_SRC_CONNECT ──SrcCap──> Request ──> STA_RX_ACCEPT_WAIT
                                                    └─REJECT─> IDLE
STA_RX_ACCEPT_WAIT ──ACCEPT──> STA_RX_PS_RDY_WAIT ──PS_RDY──> STA_RX_PS_RDY ──> IDLE
       │超时500ms                                    │
       └──────────────> STA_TX_SOFTRST <─────────────┘
STA_TX_SOFTRST ──发送失败──> STA_TX_HRST（VBUS 掉电，MCU 重启）
```

要点：

- **Soft Reset 后 Msg_ID 不清零**（见第 5.1 节）
- 任何 Request/ACCEPT/PS_RDY 等待超时 500ms 都走 Soft Reset 恢复，重试 5 次才放弃连接
- `PS_RDY` 到达时 `pd_active = pd_requested`，这是"当前生效电压"的唯一权威来源（LED 指示和 lock 功能都读它）

---

## 5. 实测踩坑记录

这些都是在真实充电器上调试得到的行为，代码里都有对应处理。

### 5.1 MessageID 严格性 → 充电器 Hard Reset 循环

**现象**：Soft Reset 后板子和充电器来回重启，串口看到 app/bootloader 反复切换。

**根因**：早期代码在收到/发送 Soft Reset 后手动 `Msg_ID = 0`。但 PD 规范里 Soft Reset 只重置**消息层计数**，且重置动作由双方各自完成、与消息流异步；PD3.0 严格源（小米）发现 MsgID 序列跳变后直接 Hard Reset → VBUS 掉到 0 → 板子断电重启进 bootloader → 20s 后又连上 → 无限循环。

**修复**：Soft Reset 路径**不再**清 Msg_ID；只有 PHY 复位（对端 Hard Reset）和物理断连才清零。

### 5.2 慢速 UART 阻塞 PD 时序

**现象**：SrcCap 一来就打印 7 行能力表（~30ms@115200），期间错过对端后续消息的 GoodCRC 窗口，源直接 Hard Reset。

**修复**：事件队列（`pd_event_t` + 16 槽环形缓冲）把所有日志暂存，只在 `PD_State == STA_IDLE / STA_SRC_CONNECT`（协议空闲）时 `pd_drain_events()` 输出；且排在任何排队的 Request 之前。这条约束是整个日志子系统的设计前提，改动时必须保留。

### 5.3 PPS 契约需要周期性保活

**现象**：PPS 请求成功（ACCEPT+PS_RDY）后 ~14s，源发 Hard Reset。

**根因**：PD 规范 tPPSRequest（SinkPPSPeriodic）要求 PPS 契约下 Sink 每 10s 内重发一次 Request，否则源认为 Sink 失联。

**修复**：`pd_sink_task()` 尾部，PPS 契约生效（`pd_pps_active`）且空闲时每 2s 静默重发当前 Request（`keepalive` 标志置位，不产生日志、不清状态机）。

### 5.4 板子由 VBUS 供电的连锁反应

WeAct 板的 LDO 从充电器 VBUS 取电，所以：

- 对端 Hard Reset（VBUS→vSafe0V）= 板子完全断电重启 → 先进 bootloader 20s
- `hrst` 命令的实测效果就是"重启板子"
- PD 协商在 bootloader 等待期完全停止，充电器 20s 无 PD 消息后回到 5V 默认

这不是 bug，是拓扑决定的，文档化避免误判。

---

## 6. 与 MIPPS 的关系

MIPPS 握手发生在首次 `PS_RDY` 之后（`STA_RX_PS_RDY` 状态里触发），用到的消息原语（DR_SWAP、VDM、GET_SRC_CAP）都复用本文的消息层发送函数；握手状态机详见 [mipps_protocol.md](mipps_protocol.md)。
