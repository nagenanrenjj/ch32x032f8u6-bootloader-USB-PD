#ifndef APP_BOOT_H
#define APP_BOOT_H

#include <stdint.h>

void app_boot_init(void);
void app_boot_feed(uint8_t byte);
void app_jump_to_bootloader(void) __attribute__((noreturn));

#endif
