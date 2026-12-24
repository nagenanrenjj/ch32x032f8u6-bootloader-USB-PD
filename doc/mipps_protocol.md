# 小米 MIPPS 私有快充协议技术解析

小米充电器（魔改 PPS 方案）在标准 PD 之上加了一层私有握手，握手通过后充电器会在 Source Capabilities 里追加小米私有的高功率 PPS APDO。本文解析本工程 [src/app/pd_sink.c](../src/app/pd_sink.c) 中的完整实现，以及在小米 67W 充电器上的实测结果。

参考实现：开源项目 [0wQ/CH32X035-PD-Tester](https://github.com/0wQ/CH32X035-PD-Tester)（同为 CH32X035 平台），本工程按自己的状态机风格移植并验证。

---

## 1. 协议总览

MIPPS 握手全部发生在标准 PD 消息层之上，流程：

```text
            标准 PD 协商（固定档 5V）
                      │ PS_RDY
                      ▼
                DR_SWAP ───────────► ACCEPT（本机变 DFP）
                      ▼
        Structured VDM: Discover Identity ──► ACK
                      ▼
        Structured VDM: Discover SVIDs ─────► ACK（SVID 列表含 0x2717）
                      ▼
        7 条小米 Unstructured VDM 挑战（VDM1..VDM7）──► 各自 UVDM 回复
                      ▼
                GET_SRC_CAP ──────────► 新的 SrcCap（含 MIPPS PPS APDO）
                      ▼
            正常 PPS 请求流程请求私有档位
```

核心思想：充电器把小米手机当"USB 主机"看待。手机先 `DR_SWAP` 把数据角色换成 DFP（主机），然后以主机身份发小米私有 VDM"报暗号"，对上后才开放私有档位。

---

## 2. 为什么要 DR_SWAP

PD 规范中 VDM 的 Discover Identity 本应任意角色都可发起，但小米的私有处理只挂在 DFP 侧：

- 不做 DR_SWAP 直接发 VDM → 充电器不响应或回 NOT_SUPPORTED
- DR_SWAP 被拒（REJECT）→ 该充电器不支持 MIPPS，握手终止，不影响标准 PD

**实现要点（踩过的坑）**：DR_SWAP 被接受后，本机数据角色变为 DFP，之后**所有发出的消息（含中断里的 GoodCRC）的 PortDataRole 位都要置 1**：

```c
case DEF_TYPE_ACCEPT:
    if (state == STA_MIPPS_DRSWAP_WAIT) {
        pd_ctl.Flag.Bit.PD_Role = 1;      /* 切换角色标志 */
        pd_ctl.PD_State = STA_MIPPS_DISC_ID_SEND;
    }

/* GoodCRC 构造（USBPD_IRQHandler 内）也随之变化 */
pd_ack_buf[0] = 0x01 | (rx[0] & 0xC0) |
                (pd_ctl.Flag.Bit.PD_Role ? 0x20 : 0);
```

漏掉 GoodCRC 里的角色位时，VDM 消息本身能发出去，但充电器认为 CRC 回包角色错误，直接丢弃——表现为 VDM 全部超时。

---

## 3. Structured VDM 阶段

VDM 头 32bit，关键位段：

```text
bits31:16  SVID          （标准 USB-IF 用 0xFF00）
bit15      VDM Type      （0=Unstructured, 1=Structured）
bits13:12  版本
bits7:8    Object Position
bits7:6    Command Type  （0=REQ, 1=ACK, 2=NAK, 3=BUSY）
bits4:0    Command       （1=Discover Identity, 2=Discover SVIDs）
```

### 3.1 Discover Identity

```
发送: VDM = 0xFF008001  (SVID=0xFF00, Structured, REQ, Discover Identity)
```

充电器回 ACK（ID Header VDO 等一串 VDO）。本实现**不解析内容**，收到 `vdm_type=1 && cmd_type=ACK && cmd=1` 即进下一步。

### 3.2 Discover SVIDs

```
发送: VDM = 0xFF008002
```

ACK 的后续 VDO 是 SVID 列表，每个 VDO 装 2 个 SVID（低 16bit + 高 16bit），全 0 表示列表结束。**判据：列表中是否出现 `0x2717`（小米 USB VID）**：

```c
static uint8_t pd_vdm_has_xiaomi_vid(uint8_t num_do)
{
    for (i = 0; i < num_do - 1; i++) {
        vdo = ...;
        if ((vdo & 0xFFFF) == 0x2717 || (vdo >> 16) == 0x2717) return 1;
        if (vdo == 0) break;
    }
    return 0;
}
```

- 含 0x2717 → 走 VDM 挑战序列
- 不含 → 直接 `GET_SRC_CAP` 跳过（普通 PD 充电器路径）

对收到 Structured VDM REQ（充电器主动问我们）的情况，回 NAK（cmd_type=2，原 SVID/命令回填）。

---

## 4. Unstructured VDM 挑战序列（7 条）

这是小米私有协议的核心——一组固定"密码"VDO。收到回复（任何 UVDM）即视为通过，进入下一条；NOT_SUPPORTED 时跳过当前条继续；单条等待超时 1s 终止握手。

| 步骤 | VDO 序列（32bit each） |
| --- | --- |
| VDM1 | `0x27170101` |
| VDM2 | `0x27170103` |
| VDM3 | `0x27170104`, `0x09604EB9`, `0xAD37E17B`, `0xD6B2A4F2`, `0xA3515984` |
| VDM4 | `0x27170105`, `0x7B00768F`, `0x99722A0C`, `0xBCD413B2`, `0x6A7B7C56` |
| VDM5 | `0x27170106`, `0x00000001` |
| VDM6 | `0x27170108`, `0xC21EAB20`, `0xD9B9A48D`, `0x62327F59`, `0x1C0788A5` |
| VDM7 | `0x27170107`, `0x00000001` |

（VDM3/4/6 的多字挑战数据疑似与充电器型号/序列号相关的运算结果，逆向社区抓包还原；实测对小米 67W 直接可用。）

识别 UVDM：`bit15 == 0` 即 Unstructured。回复同样是无结构 VDM，不看内容，"有回包"就算过。

---

## 5. GET_SRC_CAP 与私有 PDO

7 条挑战全过后发 `GET_SRC_CAP`（控制消息 0x07），充电器回一份**新的** Source Capabilities。此后的处理完全复用标准路径：`pd_parse_src_cap()` 解析，MIPPS 档位就是**普通的 PPS APDO 格式**，与标准 PPS 的位段定义一致。

### 5.1 小米 67W 实测结果

握手前（标准 PD）：

```text
PDO[1] fixed 5000mV 3000mA
PDO[2] fixed 9000mV 3000mA
PDO[3] fixed 15000mV 3000mA
PDO[4] fixed 20000mV 3250mA
```

握手后：

```text
PDO[1] fixed 5000mV 3000mA
PDO[2] fixed 9000mV 3000mA
PDO[3] fixed 15000mV 3000mA
PDO[4] fixed 20000mV 3250mA
PDO[5] PPS 3600-10000mV max 6200mA   ← MIPPS
PDO[6] PPS 3600-11000mV max 6100mA   ← MIPPS（67W 档：11V×6.1A≈67W）
PDO[7] PPS 3600-20000mV max 3250mA   ← MIPPS
```

请求 11V/6.1A：`pps 11000 6100` → ACCEPT → PS_RDY，持续 20s+ 稳定（2s 保活自动重发）。

### 5.2 与普通 PPS 的区别

| | 标准 PPS | MIPPS |
| --- | --- | --- |
| APDO 位段格式 | — | 相同（复用解析/RDO 代码） |
| 电流上限 | 常见 ≤5A | 可到 6.2A（超过标准 PPS RDO 7bit 编码要注意 clamp） |
| 获取方式 | 首次 SrcCap 即包含 | 必须完成私有握手后才出现 |
| 断连/Hard Reset 后 | 重新协商即有 | 需重跑整条握手（本固件每次连接自动做一次） |

---

## 6. 实现结构（pd_sink.c 中的落点）

```text
STA_RX_PS_RDY ──(首次)──> STA_MIPPS_DRSWAP_SEND/WAIT
    → DISC_ID_SEND/WAIT → DISC_SVID_SEND/WAIT ──(含0x2717?)──┐
                              │不含                            │
                              ▼                                ▼
                       STA_MIPPS_GETSRC_SEND/WAIT <── VDM1..VDM7_SEND/WAIT（两两成对）
                              │
                              ▼ 收到新 SrcCap
                    EV_MIPPS(applied) + EV_CAPS（正常解析请求）
```

- 状态值 40+，避开 WCH `CC_STATUS` 枚举（其 `PD_State` 字段类型是 CC_STATUS，所以发送/等待状态对用 `(CC_STATUS)` 强转）
- `IS_MIPPS_WAIT()` / `IS_MIPPS_VDM_WAIT()` 宏判断等待类状态
- 每个等待态超时 1s → `pd_mipps_fail()` 回 IDLE，串口提示 `MIPPS handshake failed (state N)`
- `mipps` 命令可手动重跑；`pd_mipps_done` 标志进 `status` 输出
- 失败完全无副作用：标准 PD/PPS 功能照常

### 6.1 与电压锁定的联动

`lock` 在 MIPPS PPS 档上电恢复的时序：

```text
上电 → 标准 SrcCap（只有4档）→ 按锁定值匹配失败 → 默认5V
     → PS_RDY → MIPPS握手 → GET_SRC_CAP → 新SrcCap（含MIPPS档）
     → 锁定值匹配 PPS 11V 成功 → Request 11V/6.1A
```

即锁定 MIPPS 档时，恢复会"分两步"：先 5V 完成握手，握手后的第二次 SrcCap 里才切到锁定电压。实测该路径掉电重启后可正确恢复 11V/6.1A。

---

## 7. 合规性说明

MIPPS 为小米未公开的私有协议；本实现基于社区逆向成果（抓包得到的固定 VDM 序列），仅在自有硬件上做兼容性验证用途。小米 2025 年起向行业免费开放"澎湃秒充"协议并逐步兼容标准 PPS（新机型可直接 100W PPS），新充电器上此握手可能不再必要。
