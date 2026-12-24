#include <string.h>
#include "boot_config.h"
#include "boot_protocol.h"
#include "proto.h"
#include "uart.h"

enum {
    RX_SOF1 = 0,
    RX_SOF2,
    RX_CMD,
    RX_LEN_LO,
    RX_LEN_HI,
    RX_PAYLOAD,
    RX_CRC_LO,
    RX_CRC_HI,
};

static uint8_t rx_state;
static uint8_t rx_cmd;
static uint16_t rx_len;
static uint16_t rx_idx;
static uint8_t rx_crc_lo;
static uint32_t rx_last_ms;

static void rx_reset(void)
{
    rx_state = RX_SOF1;
    rx_cmd = 0;
    rx_len = 0;
    rx_idx = 0;
    rx_crc_lo = 0;
}

void bl_proto_reset(void)
{
    rx_reset();
}

int bl_proto_poll(bl_frame_t *frame, uint32_t now_ms)
{
    uint8_t b;

    if (rx_state != RX_SOF1 && (uint32_t)(now_ms - rx_last_ms) > BL_FRAME_GAP_TIMEOUT_MS) {
        rx_reset();
    }

    while (uart_read_byte(&b)) {
        rx_last_ms = now_ms;

        switch (rx_state) {
        case RX_SOF1:
            if (b == BL_SOF1) {
                rx_state = RX_SOF2;
            }
            break;
        case RX_SOF2:
            if (b == BL_SOF2) {
                rx_state = RX_CMD;
            } else if (b != BL_SOF1) {
                rx_state = RX_SOF1;
            }
            break;
        case RX_CMD:
            rx_cmd = b;
            rx_state = RX_LEN_LO;
            break;
        case RX_LEN_LO:
            rx_len = b;
            rx_state = RX_LEN_HI;
            break;
        case RX_LEN_HI:
            rx_len |= (uint16_t)b << 8;
            rx_idx = 0;
            if (rx_len > BL_MAX_PAYLOAD) {
                rx_reset();
            } else if (rx_len == 0u) {
                rx_state = RX_CRC_LO;
            } else {
                rx_state = RX_PAYLOAD;
            }
            break;
        case RX_PAYLOAD:
            frame->payload[rx_idx++] = b;
            if (rx_idx >= rx_len) {
                rx_state = RX_CRC_LO;
            }
            break;
        case RX_CRC_LO:
            rx_crc_lo = b;
            rx_state = RX_CRC_HI;
            break;
        case RX_CRC_HI: {
            uint8_t cmd = rx_cmd;
            uint16_t len = rx_len;
            uint16_t crc_rx = (uint16_t)rx_crc_lo | ((uint16_t)b << 8);
            uint8_t len_bytes[2] = {(uint8_t)len, (uint8_t)(len >> 8)};
            uint16_t crc = bl_crc16_update(0xFFFFu, &cmd, 1);
            crc = bl_crc16_update(crc, len_bytes, 2);
            crc = bl_crc16_update(crc, frame->payload, len);
            rx_reset();
            if (crc == crc_rx) {
                frame->cmd = cmd;
                frame->len = len;
                return 1;
            }
            break;
        }
        default:
            rx_reset();
            break;
        }
    }
    return 0;
}

void bl_proto_send(uint8_t cmd, const uint8_t *payload, uint16_t len)
{
    static uint8_t tx_frame[BL_MAX_FRAME_SIZE];
    uint16_t i = 0;

    if (len > BL_MAX_PAYLOAD) {
        return;
    }
    tx_frame[i++] = BL_SOF1;
    tx_frame[i++] = BL_SOF2;
    tx_frame[i++] = cmd;
    tx_frame[i++] = (uint8_t)len;
    tx_frame[i++] = (uint8_t)(len >> 8);
    if (len) {
        memcpy(&tx_frame[i], payload, len);
        i = (uint16_t)(i + len);
    }
    uint16_t crc = bl_crc16_update(0xFFFFu, &tx_frame[2], 3u);
    crc = bl_crc16_update(crc, payload, len);
    tx_frame[i++] = (uint8_t)crc;
    tx_frame[i++] = (uint8_t)(crc >> 8);
    uart_send(tx_frame, i);
}
