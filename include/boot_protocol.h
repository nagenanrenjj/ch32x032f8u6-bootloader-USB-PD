#ifndef BOOT_PROTOCOL_H
#define BOOT_PROTOCOL_H

#include <stdint.h>

/* Frame: AA 55 | CMD | LEN_LO LEN_HI | PAYLOAD[LEN] | CRC16_LO CRC16_HI
 * CRC16 is CRC-16/CCITT-FALSE over CMD + LEN + PAYLOAD.
 * Host -> device commands use CMD; device replies with (CMD | 0x80) and
 * payload[0] = status. */
#define BL_SOF1                 0xAAu
#define BL_SOF2                 0x55u
#define BL_HEADER_SIZE          5u
#define BL_CRC_SIZE             2u

#define BL_RESPONSE_FLAG        0x80u

#define BL_CMD_PING             0x01u
#define BL_CMD_ERASE            0x02u
#define BL_CMD_WRITE            0x03u
#define BL_CMD_FINISH           0x04u
#define BL_CMD_GO               0x05u
#define BL_CMD_RESET            0x06u

#define BL_STATUS_OK            0x00u
#define BL_STATUS_ERR_CMD       0x01u
#define BL_STATUS_ERR_ARG       0x02u
#define BL_STATUS_ERR_FLASH     0x03u
#define BL_STATUS_ERR_SEQ       0x04u
#define BL_STATUS_ERR_CRC       0x05u
#define BL_STATUS_ERR_NO_APP    0x06u
#define BL_STATUS_ERR_STATE     0x07u

#define BL_PAGE_DATA_MAX        256u
#define BL_MAX_PAYLOAD          (4u + BL_PAGE_DATA_MAX)
#define BL_MAX_FRAME_SIZE       (BL_HEADER_SIZE + BL_MAX_PAYLOAD + BL_CRC_SIZE)

static inline uint32_t bl_get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void bl_put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static inline uint16_t bl_crc16_update(uint16_t crc, const uint8_t *data, uint32_t len)
{
    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static inline uint32_t bl_crc32_update(uint32_t crc, const uint8_t *data, uint32_t len)
{
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            if (crc & 1u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static inline uint32_t bl_crc32(const uint8_t *data, uint32_t len)
{
    return ~bl_crc32_update(0xFFFFFFFFu, data, len);
}

#endif
