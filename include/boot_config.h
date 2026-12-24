#ifndef BOOT_CONFIG_H
#define BOOT_CONFIG_H

#include <stdint.h>

#define BL_VERSION_MAJOR        1u
#define BL_VERSION_MINOR        0u
#define BL_PROTOCOL_VERSION     1u

/* WCH code address space (linker ORIGIN, reset fetch at 0x00000000).
 * Partition: bootloader 0x00000000 (12 KB), app 0x00003000 (50 KB max). */
#define BL_CODE_ADDR            0x00000000u
#define APP_ADDR                (BL_CODE_ADDR + BL_RESERVED_SIZE)

/* Flash controller / data alias of the same flash (used for erase/write). */
#define BL_FLASH_ALIAS          0x08000000u
#define BL_FLASH_SIZE           (62u * 1024u)
#define BL_RESERVED_SIZE        (12u * 1024u)
#define BL_PAGE_SIZE            256u
#define BL_META_MAGIC           0x424F4F54u /* "BOOT" */
#define APP_FLASH_ADDR          (BL_FLASH_ALIAS + APP_ADDR)
#define BL_META_ADDR            (BL_FLASH_ALIAS + BL_FLASH_SIZE - BL_PAGE_SIZE)
#define APP_MAX_SIZE            (BL_FLASH_SIZE - BL_RESERVED_SIZE - BL_PAGE_SIZE)

/* Power-on wait for a serial host before jumping to an existing app. */
#define BL_BOOT_WAIT_MS         20000u
/* Discard a half-received frame after this idle time. */
#define BL_FRAME_GAP_TIMEOUT_MS 200u

/* UART used by bootloader and app: USART2, TX=PA2, RX=PA3, 115200 8N1. */
#define BL_UART_BAUDRATE        115200u
#define BL_UART_USE_USART2      1

/* App jumps back to bootloader when this character sequence is received. */
#define APP_BOOT_MAGIC          "CH32_BOOT"
#define APP_BOOT_MAGIC_LEN      (sizeof(APP_BOOT_MAGIC) - 1u)

#endif
