#ifndef BOOTLOADER_PROTO_H
#define BOOTLOADER_PROTO_H

#include <stdint.h>
#include "boot_protocol.h"

typedef struct {
    uint8_t cmd;
    uint16_t len;
    uint8_t payload[BL_MAX_PAYLOAD];
} bl_frame_t;

void bl_proto_reset(void);
int  bl_proto_poll(bl_frame_t *frame, uint32_t now_ms);
void bl_proto_send(uint8_t cmd, const uint8_t *payload, uint16_t len);

#endif
