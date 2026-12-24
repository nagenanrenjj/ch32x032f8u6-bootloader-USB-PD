#include <string.h>
#include "ch32x035.h"
#include "boot_config.h"
#include "app_boot.h"
#include "uart.h"
#include "mode_switch.h"
#include "pd_sink.h"

static uint8_t magic_window[APP_BOOT_MAGIC_LEN];
static uint32_t magic_pos;

void app_boot_init(void)
{
    magic_pos = 0;
}

__attribute__((noreturn)) void app_jump_to_bootloader(void)
{
    __disable_irq();
    SysTick->CTLR = 0;
    SysTick->SR = 0;
    for (int i = 0; i < 8; i++) {
        NVIC->IRER[i] = 0xFFFFFFFFu;
        NVIC->IPRR[i] = 0xFFFFFFFFu;
    }
    pd_sink_deinit();
    uart_deinit();
    __asm__ volatile("fence.i" ::: "memory");

    mode_switch_ecall((uint32_t)BL_CODE_ADDR);
}

void app_boot_feed(uint8_t byte)
{
    magic_window[magic_pos++] = byte;
    if (magic_pos < APP_BOOT_MAGIC_LEN) {
        return;
    }
    if (memcmp(magic_window, APP_BOOT_MAGIC, APP_BOOT_MAGIC_LEN) == 0) {
        app_jump_to_bootloader();
    }
    memmove(magic_window, magic_window + 1, APP_BOOT_MAGIC_LEN - 1u);
    magic_pos = APP_BOOT_MAGIC_LEN - 1u;
}
