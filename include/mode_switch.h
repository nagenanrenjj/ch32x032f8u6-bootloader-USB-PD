#ifndef MODE_SWITCH_H
#define MODE_SWITCH_H

#include <stdint.h>

/* Trap from user mode to the M-mode ecall handler, which returns to `target`
 * with machine privilege and interrupts disabled. */
void mode_switch_ecall(uint32_t target) __attribute__((noreturn));

#endif
