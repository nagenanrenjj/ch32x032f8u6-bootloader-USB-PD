# CH32X035 Bootloader 跳转技术解析

本文分析本工程 bootloader 与 app 之间的双向跳转机制，重点解释为什么"跳转"在这颗芯片上不是简单地 `jmp`，以及当前实现是如何解决的。

相关源码：

- [src/bootloader/main.c](../src/bootloader/main.c) — `jump_to_app()`
- [src/app/app_boot.c](../src/app/app_boot.c) — `app_jump_to_bootloader()`
- [src/common/privilege_switch.S](../src/common/privilege_switch.S) — 特权级切换蹦床
- [src/app/pd_sink.c](../src/app/pd_sink.c) — `pd_sink_deinit()`

---

## 1. 为什么跳转是个"问题"

### 1.1 常见误解：M3/M4 式跳转不适用

在 Cortex-M 上，bootloader 跳转 app 的标准做法是：

```c
app_entry = *(uint32_t *)(APP_ADDR + 4);
__set_MSP(*(uint32_t *)APP_ADDR);
((void (*)(void))app_entry)();
```

即读向量表拿栈指针和复位地址，然后函数指针跳转。中断向量表偏移再靠 `SCB->VTOR` 重定位。

CH32X035 是 RISC-V（青稞 V4C 内核），**没有向量表指针寄存器、没有 MSP**：

- 中断入口由 `mtvec` CSR 指定，且本 SDK 的启动代码把 `mtvec` 直接指向本镜像自己的 `.vector` 段（见 startup_ch32x035.S 中 `la t0, _vector_base; ori t0, t0, 3; csrw mtvec, t0`）。
- 跳转到另一个镜像后，`mtvec` 仍指向旧镜像的向量表，任何中断都会跳回 bootloader 的处理函数——这正是很多 WCH 双区工程"跳过去就跑飞"的第一个坑。

### 1.2 第二个坑：特权级

WCH noneos-sdk 的启动代码在 `handle_reset` 尾部用 `mret` 进入 `main()`，此时 `mstatus.MPP` 被设为 U-mode（`li t0, 0x88; csrw mstatus, t0`），也就是说 **main 平时跑在 U-mode**，只有中断/异常才进 M-mode。

而一个刚复位的固件预期自己是复位状态（M-mode、中断关闭）。如果 app 的 main 也跑在 U-mode，后续任何 `ecall`/`csrw` 类特权操作（例如本项目 app 里跳回 bootloader 用的 ecall 蹦床）都会行为异常。

### 1.3 第三个坑：硬件外设状态

bootloader 跳走之前开着 SysTick（1ms 心跳）、USART2、NVIC。app 一进来如果直接使能自己的中断，会和残留的 SysTick 中断、UART RX 中断互相干扰。跳转前必须逐个关闭并清标志。

---

## 2. 解决方案：ecall 蹦床 + M-mode 切换

### 2.1 privilege_switch.S 汇编蹦床

WCH 启动文件的向量表里，`Ecall_M_Mode_Handler`（异常号 11）和 `Ecall_U_Mode_Handler`（异常号 8）两个槽位都放了这个同一个蹦床：

```asm
Ecall_U_Mode_Handler:
Ecall_M_Mode_Handler:
    csrw mepc, a0      # 把目标地址写入 mepc
    fence.i            # 指令流水同步
    li t0, 0x1800      # MIE=1, MPP=M-mode
    csrw mstatus, t0
    mret               # "返回"到目标地址，且已处于 M-mode
```

原理：`mret` 会跳到 `mepc`，并把 `mstatus.MPP` 写回 `mstatus.MIE/MPLM`。只要提前把 `mepc` 改成目标固件入口、把 `MPP` 设为 M-mode，`mret` 就变成一次"带特权级切换的强制跳转"。

`mode_switch_ecall(addr)` 是它的 C 封装：先 `ecall` 触发异常进入蹦床，蹦床按 `a0`（第一个参数寄存器）完成跳转。调用后原地死循环 `1: j 1b` 只是编译器保护，实际不会执行到。

> 为什么不直接在 C 里 `csrw mepc`？因为 U-mode 下 `csrw mepc` 是非法指令，必须先进 M-mode（靠 ecall 异常）才能写。

### 2.2 bootloader → app：jump_to_app()

```c
static __attribute__((noreturn)) void jump_to_app(void)
{
    __disable_irq();
    SysTick->CTLR = 0;          /* 停 SysTick */
    SysTick->SR = 0;
    NVIC->IRER[0..1] = 0xFFFFFFFF;   /* 清所有中断使能 */
    NVIC->IPRR[0..1] = 0xFFFFFFFF;   /* 清所有 pending */
    uart_deinit();
    __asm__ volatile("fence.i" ::: "memory");

    mode_switch_ecall((uint32_t)APP_ADDR);
}
```

要点：

1. **停表、关中断、清 pending**——否则 app 刚启动就会被 bootloader 的 SysTick 中断打回旧向量表。
2. **`fence.i`**——RISC-V 没有统一的 I-cache 维护，WCH 手册要求改写代码/切换执行区域前执行 `fence.i` 刷新流水线。
3. **跳转目标直接是 `APP_ADDR`（0x00003000）**，而不是 app 内某个函数。因为 app 镜像在 0x3000 的第一条指令就是启动文件的 `j handle_reset`（WCH 启动文件头部 `.init` 段），跳过去等于让 app 完整执行一次"复位初始化"：重设 `gp/sp`、搬 `.data`、清 `.bss`、重设 `mtvec` 到 app 自己的向量表、进 `main`。app 无需知道自己是被 bootloader 叫起来的。

`boot_app_header_ok()` 的校验正是利用了这一点：检查 app 首字是否为 `0x6F`（`j` 指令的 opcode 高 7 位），防止跳进一块空 Flash。

### 2.3 app → bootloader：app_jump_to_bootloader()

方向反过来同理，但多两步：

```c
pd_sink_deinit();   /* 关 TIM2 / USBPD 中断，避免跳转后误触发 */
uart_deinit();
NVIC->IRER/IPRR 8 组全部清零   /* X035 有 8 组 NVIC 寄存器 */
```

注意 `NVIC->IRER` 数组长度：bootloader 只清了 2 组（因为 bootloader 自己只用到 SysTick/UART），app 侧清满 8 组（X035 外设多，USBPD/TIM2 中断号都靠后）。

### 2.4 进入 bootloader 的触发：字符流窗口匹配

app 无法提前知道宿主会发什么，所以在 `uart` 收包路径上挂了一个滑窗匹配器 `app_boot_feed()`：

```c
magic_window[magic_pos++] = byte;
if (magic_pos < APP_BOOT_MAGIC_LEN) return;
if (memcmp(magic_window, APP_BOOT_MAGIC, APP_BOOT_MAGIC_LEN) == 0)
    app_jump_to_bootloader();
memmove(...);  /* 窗口滑动一格 */
```

任意时刻串口字节流中出现 `CH32_BOOT` 九个字符（不需要换行、不需要在命令行开头）即触发。上传脚本 `tools/ch32_upload.py` 就是不停发这串魔数来"敲门"。

---

## 3. 时序与验证

跳转成功的关键时序（实测）：

```text
[APP] 收到 CH32_BOOT
  → app_jump_to_bootloader()（<1ms，关外设）
  → mode_switch_ecall(0x0)
CH32X032 bootloader v1.0      ← bootloader banner
app: present
waiting 20s for serial firmware...
```

两个容易踩的坑实测记录：

| 现象 | 原因 | 对策 |
| --- | --- | --- |
| 跳转后 app 随机跑飞/进 HardFault | `mtvec` 仍指向 bootloader 向量表，SysTick 中断把执行流拽回去 | 关 SysTick + 清 NVIC + 目标为镜像入口而非函数 |
| app 里 ecall 直接 illegal instruction | app main 在 U-mode，`csrw mepc` 非法 | 统一用 `mode_switch_ecall` 蹦床，app 侧跳转前也先 `ecall` 进 M-mode |
| 跳转瞬间串口吐一个杂字节 | `uart_deinit` 前移位寄存器未排空 | 无害，升级脚本帧同步从 `AA 55` 开始搜索，可忽略 |

---

## 4. Flash 分区与自校验

```
0x00000000  bootloader (12KB, 实际 ~8.5KB)
0x00002F00  电压锁定配置页（256B，app 写，bootloader/升级不触碰）
0x00003000  app（最大 50944B）
0x0000F700  app 元数据页（256B：magic + size + CRC32）
```

- bootloader 上电先 `boot_app_is_valid()`：magic 匹配 + 首字 opcode 校验 + 全镜像 CRC32。
- 升级流程 `FINISH` 命令里 bootloader 现算 CRC32 与宿主比对，一致才写元数据页、置 `image_ok`。
- 20 秒窗口内收到**任何**合法帧（含 PING）都会把 `auto_jump` 清零——这就是为什么升级脚本先 PING 一下就能"锁住"bootloader 不跳走，直到 GO/RESET。
