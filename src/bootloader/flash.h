#ifndef BOOTLOADER_FLASH_H
#define BOOTLOADER_FLASH_H

#include <stdint.h>

int boot_flash_erase_app(uint32_t length);
int boot_flash_write_page(uint32_t offset, const uint8_t *data, uint32_t len);
int boot_flash_write_meta(uint32_t size, uint32_t crc32);
int boot_app_header_ok(void);
int boot_app_is_valid(void);

#endif
