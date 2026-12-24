#include <string.h>
#include "ch32x035.h"
#include "boot_config.h"
#include "boot_protocol.h"
#include "flash.h"

static uint32_t page_buf[BL_PAGE_SIZE / 4u] __attribute__((aligned(4)));

int boot_flash_erase_app(uint32_t length)
{
    if (length == 0u || length > APP_MAX_SIZE) {
        return -1;
    }
    uint32_t aligned = (length + BL_PAGE_SIZE - 1u) & ~(BL_PAGE_SIZE - 1u);

    __disable_irq();
    FLASH_Status status = FLASH_ROM_ERASE(BL_META_ADDR, BL_PAGE_SIZE);
    if (status == FLASH_COMPLETE) {
        status = FLASH_ROM_ERASE(APP_FLASH_ADDR, aligned);
    }
    __enable_irq();
    return status == FLASH_COMPLETE ? 0 : -1;
}

int boot_flash_write_page(uint32_t offset, const uint8_t *data, uint32_t len)
{
    if (len == 0u || len > BL_PAGE_SIZE || (offset & (BL_PAGE_SIZE - 1u)) != 0u ||
        offset > APP_MAX_SIZE || len > APP_MAX_SIZE - offset) {
        return -1;
    }

    uint8_t *buf = (uint8_t *)page_buf;
    memset(buf, 0xFF, BL_PAGE_SIZE);
    memcpy(buf, data, len);

    __disable_irq();
    FLASH_Status status = FLASH_ROM_WRITE(APP_FLASH_ADDR + offset, page_buf, BL_PAGE_SIZE);
    __enable_irq();
    if (status != FLASH_COMPLETE) {
        return -1;
    }

    const uint8_t *flash = (const uint8_t *)(APP_FLASH_ADDR + offset);
    for (uint32_t i = 0; i < BL_PAGE_SIZE; i++) {
        if (flash[i] != buf[i]) {
            return -1;
        }
    }
    return 0;
}

int boot_flash_write_meta(uint32_t size, uint32_t crc32)
{
    uint8_t *buf = (uint8_t *)page_buf;
    memset(buf, 0xFF, BL_PAGE_SIZE);
    bl_put_le32(&buf[0], BL_META_MAGIC);
    bl_put_le32(&buf[4], size);
    bl_put_le32(&buf[8], crc32);

    __disable_irq();
    FLASH_Status status = FLASH_ROM_WRITE(BL_META_ADDR, page_buf, BL_PAGE_SIZE);
    __enable_irq();
    if (status != FLASH_COMPLETE) {
        return -1;
    }

    const uint8_t *flash = (const uint8_t *)BL_META_ADDR;
    return memcmp(flash, buf, 12u) == 0 ? 0 : -1;
}

int boot_app_header_ok(void)
{
    uint32_t first = *(volatile const uint32_t *)APP_FLASH_ADDR;
    /* The WCH startup code begins with "j handle_reset" (JAL x0, imm, opcode 0x6F). */
    return (first & 0x7Fu) == 0x6Fu;
}

int boot_app_is_valid(void)
{
    const uint8_t *meta = (const uint8_t *)BL_META_ADDR;
    uint32_t magic = bl_get_le32(&meta[0]);
    uint32_t size = bl_get_le32(&meta[4]);
    uint32_t crc = bl_get_le32(&meta[8]);

    if (magic != BL_META_MAGIC || size == 0u || size > APP_MAX_SIZE) {
        return 0;
    }
    if (!boot_app_header_ok()) {
        return 0;
    }
    return bl_crc32((const uint8_t *)APP_FLASH_ADDR, size) == crc;
}
