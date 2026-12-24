    .section .text.privilege_switch, "ax", @progbits

    .global Ecall_U_Mode_Handler
    .global Ecall_M_Mode_Handler
    .global mode_switch_ecall
    .type Ecall_U_Mode_Handler, @function
    .type Ecall_M_Mode_Handler, @function
    .type mode_switch_ecall, @function

/* WCH non-RTOS startup leaves main() in U-mode after mret. A firmware entry
 * expects the reset state (M-mode, interrupts off), so switch back before
 * handing over control. Both ecall slots share the same trampoline. */
Ecall_U_Mode_Handler:
Ecall_M_Mode_Handler:
    csrw mepc, a0
    fence.i
    li t0, 0x1800
    csrw mstatus, t0
    mret

mode_switch_ecall:
    ecall
1:
    j 1b
