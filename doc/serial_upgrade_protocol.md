# 串口升级协议技术解析

本文解析 bootloader 的串口固件升级协议设计：帧格式、命令状态机、断点续传处理，以及宿主脚本 [tools/ch32_upload.py](../tools/ch32_upload.py) 的对应实现。

---

## 1. 设计约束

- 传输层只有 115200 8N1 UART，无硬件流控
- 目标固件最大 50944 字节，升级过程须可靠（写坏 = 板子变砖，只能拆 WCH-Link 救）
- 宿主可能是任意 OS / 任意终端软件占用过串口，协议必须能从脏字节流中同步
- bootloader 只有 12KB 预算（实际占用 ~8.5KB，还要留锁定配置页）

由此得到的设计选择：**短帧 + 双字节帧头 + CRC16 + 应答式（stop-and-wait）传输 + 全镜像 CRC32 终验**。

---

## 2. 帧格式

```text
┌──────┬──────┬─────┬─────────────┬───────────────┬─────────────┐
│ 0xAA │ 0x55 │ CMD │ LEN_LO LEN_HI│  PAYLOAD[LEN] │ CRC16_LO HI │
└──────┴──────┴─────┴─────────────┴───────────────┴─────────────┘
 帧头        命令   小端长度 ≤260     命令数据        CRC-16/CCITT-FALSE
```

- **CRC16 范围**：`CMD + LEN + PAYLOAD`（不含帧头）。CRC-16/CCITT-FALSE（初值 0xFFFF，多项式 0x1021），查表可用 256 字节表，但 bootloader 空间富余时直接位循环（16 次移位/字节），代码更小
- **最大帧长**：5 + 260 + 2 = 267 字节，@115200 约 23ms 一帧，超时检测粒度足够
- **应答格式**：`CMD | 0x80`，`payload[0]` = 状态码。PING 会多带协议版本/入口地址等 11 字节信息

状态码：

```text
0x00 OK        0x01 未知命令    0x02 参数错误
0x03 Flash失败 0x04 顺序错误    0x05 CRC错误
0x06 无有效APP 0x07 状态错误
```

---

## 3. 命令与状态机

bootloader 侧 `handle_frame()` 维护三个变量：`upload_size`、`next_offset`、`programming`。

```text
          ┌────────────────────────────────────────────┐
          │                                            │
PING ─────┼─（任何时候可用，返回版本/入口/容量）          │
          │                                            │
ERASE ────┼─ programming=1, next_offset=0              │
          │   （擦 APP 区 + 旧元数据页）                 │
          ▼                                            │
WRITE ────┤   offset 必须 == next_offset 且 256 对齐      │
          │   否则回 0x04 (SEQ)，响应带当前 next_offset   │
          │                                            │
FINISH ───┤   校验 size/crc，全镜像 CRC32 对比，          │
          │   写元数据页，image_ok=1                     │
          ▼                                            │
GO ───────┴── image_ok && 校验通过 → 跳转 APP            │
RESET ──────── 系统复位（重新 20s 等待）                  │
```

### 3.1 stop-and-wait 与断点同步

每帧 WRITE 都等应答再发下一帧（宿主脚本 `Link.request()` 串行收发）。好处：

- bootloader 无需环形缓冲，`bl_proto_poll()` 主循环轮询即可（中断里只做 UART RX 单字节）
- **丢帧自愈**：WRITE 响应里带 `next_offset`，宿主发现 `next_offset != 预期` 或收到 0x04 时，可据此重发对齐页（脚本实现了该路径）

### 3.2 帧同步（脏字节流恢复）

宿主侧 `FrameReader._pop_frame()` 的滑动搜索：

1. 找不到 `AA 55` → 缓冲清空（保留孤立末尾 `0xAA` 以防帧头被劈开）
2. 找到帧头但 CRC 校验失败 → 从第二个字节继续搜（跳过假帧头）
3. 长度字段 > 260 → 同样跳过（防恶意/损坏长度把同步拖死）

实测场景：串口之前被 cutecom 占用、波特率残留 garbage、或 APP→bootloader 跳转瞬间的杂散字节，都靠这套同步吃掉。

---

## 4. 安全网设计

### 4.1 双 CRC 防护

- **帧 CRC16**：防单帧 UART 误码（115200 无校验位，长线/劣质 USB 转串口会有误码）
- **全镜像 CRC32**：`FINISH` 时 bootloader 从 Flash 现算一遍与宿主 `zlib.crc32` 结果比对——防止"帧帧都对但整体写错区"（如页偏移 bug）这种帧级校验抓不住的问题

### 4.2 元数据页 = 原子提交

APP 区末尾独立 256B 元数据页（`0x0800F700`）：

```text
+0  magic 0x424F4F54 ("BOOT")
+4  size
+8  crc32
```

`FINISH` 成功才写它；`boot_app_is_valid()` 上电只认 magic+size+首字 opcode+CRC32 全部通过。升级中途断电的后果：

- 写了 APP 没写元数据 → 旧元数据 magic 仍在但 size/CRC 与新镜像不匹配 → 判无效，留在 bootloader 等待重试——**不会跳进半截固件**
- 元数据页写坏（理论 256B 页写要么成要么不成）→ 判无效，同上

即"提交点"被收敛到单页原子写，这是整个方案不会变砖的关键。

### 4.3 入口指令字校验

`boot_app_header_ok()` 检查 app 首字 opcode 高 7 位 == `0x6F`（`j handle_reset`）。防御 CRC 碰撞之外的低级错误（比如把 bin 烧错到错误偏移，首字不是跳转指令就拒绝 GO）。

---

## 5. 进入 bootloader 的两条路径

1. **冷启动**：上电后 20s 等待窗口（`BL_BOOT_WAIT_MS`），窗口内收到任何合法帧即取消自动跳转
2. **APP 运行中**：串口发原始字节 `CH32_BOOT`，APP 的滑窗匹配器触发 `app_jump_to_bootloader()`（详见 [bootloader_jump.md](bootloader_jump.md)）

宿主脚本 `wait_for_bootloader()` 采用**双保险轮询**：循环里交替发魔数 `CH32_BOOT` + PING，无论板子当前在 APP 还是 bootloader（或刚 Hard Reset 重启在路上），最多一个超时周期就能会师。脚本默认 3s、本工程实际使用 `--enter-timeout 5`（VBUS 重启后 bootloader 要先跑 1s 才开串口）。

---

## 6. 宿主脚本使用

```bash
python3 tools/ch32_upload.py /dev/ttyUSB0 .pio/build/app/firmware.bin --enter-timeout 5
```

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `-b / --baud` | 115200 | 协议未做波特率自适应，固定 115200 |
| `--enter-timeout` | 3.0 | 等待 bootloader 应答秒数；VBUS 重启场景建议 5 |
| `--no-go` | 关 | 升级完停在 bootloader（比如还要连续烧多块板） |

输出示例：

```text
固件: .pio/build/app/firmware.bin (15812 字节)
发送跳转指令并等待 bootloader 响应...
已进入 bootloader v1.0，协议 v1，APP 起始 0x00003000，最大 50944 字节
擦除 APP 分区 (15812 字节)...
  写入 100% (15812/15812 字节)
校验固件 CRC32=0x2195F843 ...
跳转到业务固件...
升级完成。
```

全流程 15812 字节约 11s（页级 stop-and-wait @115200 的理论上限附近）。

---

## 7. 已知限制

- 不支持差分/压缩升级（全量擦写），对 50KB 级固件可接受
- `ERASE` 会连带擦掉电压锁定配置页**所在 bootloader 区之外**的 APP 元数据，但锁定页在 `0x08002F00`（bootloader 保留区内），不受影响
- 升级中-VBUS 掉电是安全的（见 4.2），但会回到 bootloader 重新开始
- 协议无加密/签名校验，物理接触串口即可刷机——对该用途（个人开发板）够用，产品化需加签名验证
