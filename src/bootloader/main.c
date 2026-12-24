#include "ch32x035.h"
#include "boot_config.h"
#include "boot_protocol.h"
#include "uart.h"
#include "proto.h"
#include "flash.h"
#include "mode_switch.h"

typedef enum {
    HANDLE_CONTINUE = 0,
    HANDLE_JUMP_APP,
    HANDLE_RESET,
} handle_result_t;

#define BL_LED_PORT         GPIOB
#define BL_LED_PIN          GPIO_Pin_12
#define BL_LED_INTERVAL_MS  5000u

static volatile uint32_t g_ms;

static void led_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = BL_LED_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(BL_LED_PORT, &gpio);
    GPIO_WriteBit(BL_LED_PORT, BL_LED_PIN, Bit_RESET);
}

static void tick_init(void)
{
    SysTick->CTLR = 0;
    SysTick->SR = 0;
    SysTick->CMP = SysTick->CNT + (SystemCoreClock / 1000u);
    SysTick->CTLR = 0x01u | 0x02u | 0x04u; /* STE | STIE | STCLK(HCLK) */
    NVIC_EnableIRQ(SysTick_IRQn);
}

void SysTick_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void SysTick_Handler(void)
{
    SysTick->CMP = SysTick->CNT + (SystemCoreClock / 1000u);
    SysTick->SR = 0;
    g_ms++;
}

static __attribute__((noreturn)) void jump_to_app(void)
{
    __disable_irq();
    SysTick->CTLR = 0;
    SysTick->SR = 0;
    NVIC->IRER[0] = 0xFFFFFFFFu;
    NVIC->IRER[1] = 0xFFFFFFFFu;
    NVIC->IPRR[0] = 0xFFFFFFFFu;
    NVIC->IPRR[1] = 0xFFFFFFFFu;
    uart_deinit();
    __asm__ volatile("fence.i" ::: "memory");

    mode_switch_ecall((uint32_t)APP_ADDR);
}

static void send_status(uint8_t cmd, uint8_t status)
{
    bl_proto_send((uint8_t)(cmd | BL_RESPONSE_FLAG), &status, 1u);
}

static uint32_t upload_size;
static uint32_t next_offset;
static int programming;
static int image_ok;

static handle_result_t handle_frame(const bl_frame_t *f)
{
    uint8_t resp[12];

    switch (f->cmd) {
    case BL_CMD_PING: {
        resp[0] = BL_STATUS_OK;
        resp[1] = BL_PROTOCOL_VERSION;
        resp[2] = BL_VERSION_MAJOR;
        resp[3] = BL_VERSION_MINOR;
        bl_put_le32(&resp[4], APP_ADDR);
        bl_put_le32(&resp[8], APP_MAX_SIZE);
        bl_proto_send((uint8_t)(f->cmd | BL_RESPONSE_FLAG), resp, 12u);
        break;
    }

    case BL_CMD_ERASE: {
        uint8_t status;
        if (f->len != 4u) {
            status = BL_STATUS_ERR_ARG;
        } else {
            uint32_t size = bl_get_le32(f->payload);
            if (size == 0u || size > APP_MAX_SIZE) {
                status = BL_STATUS_ERR_ARG;
            } else if (boot_flash_erase_app(size) != 0) {
                status = BL_STATUS_ERR_FLASH;
            } else {
                upload_size = size;
                next_offset = 0;
                programming = 1;
                image_ok = 0;
                status = BL_STATUS_OK;
            }
        }
        send_status(f->cmd, status);
        break;
    }

    case BL_CMD_WRITE: {
        uint8_t status;
        uint32_t offset = 0;
        if (f->len < 5u || f->len > (4u + BL_PAGE_DATA_MAX)) {
            status = BL_STATUS_ERR_ARG;
        } else {
            offset = bl_get_le32(f->payload);
            uint32_t dlen = f->len - 4u;
            if (!programming) {
                status = BL_STATUS_ERR_STATE;
            } else if ((offset & (BL_PAGE_SIZE - 1u)) != 0u || offset > upload_size ||
                       dlen > upload_size - offset) {
                status = BL_STATUS_ERR_ARG;
            } else if (offset != next_offset) {
                status = BL_STATUS_ERR_SEQ;
            } else if (boot_flash_write_page(offset, &f->payload[4], dlen) != 0) {
                status = BL_STATUS_ERR_FLASH;
            } else {
                next_offset += dlen;
                status = BL_STATUS_OK;
            }
        }
        resp[0] = status;
        bl_put_le32(&resp[1], next_offset);
        bl_proto_send((uint8_t)(f->cmd | BL_RESPONSE_FLAG), resp, 5u);
        break;
    }

    case BL_CMD_FINISH: {
        uint8_t status;
        uint32_t crc_calc = 0;
        if (f->len != 8u) {
            status = BL_STATUS_ERR_ARG;
        } else {
            uint32_t size = bl_get_le32(f->payload);
            uint32_t crc_expected = bl_get_le32(&f->payload[4]);
            if (!programming || size != upload_size || next_offset != size) {
                status = BL_STATUS_ERR_STATE;
            } else {
                crc_calc = bl_crc32((const uint8_t *)APP_FLASH_ADDR, size);
                if (crc_calc != crc_expected) {
                    status = BL_STATUS_ERR_CRC;
                } else if (!boot_app_header_ok()) {
                    status = BL_STATUS_ERR_NO_APP;
                } else if (boot_flash_write_meta(size, crc_calc) != 0) {
                    status = BL_STATUS_ERR_FLASH;
                } else {
                    image_ok = 1;
                    status = BL_STATUS_OK;
                }
            }
        }
        resp[0] = status;
        bl_put_le32(&resp[1], crc_calc);
        bl_proto_send((uint8_t)(f->cmd | BL_RESPONSE_FLAG), resp, 5u);
        break;
    }

    case BL_CMD_GO: {
        if (image_ok && boot_app_is_valid()) {
            send_status(f->cmd, BL_STATUS_OK);
            return HANDLE_JUMP_APP;
        }
        send_status(f->cmd, BL_STATUS_ERR_NO_APP);
        break;
    }

    case BL_CMD_RESET: {
        send_status(f->cmd, BL_STATUS_OK);
        return HANDLE_RESET;
    }

    default:
        send_status(f->cmd, BL_STATUS_ERR_CMD);
        break;
    }
    return HANDLE_CONTINUE;
}

int main(void)
{
    tick_init();
    led_init();
    uart_init();
    bl_proto_reset();

    upload_size = 0;
    next_offset = 0;
    programming = 0;
    image_ok = boot_app_is_valid();

    uart_send_str("\r\nCH32X032 bootloader v1.0\r\n");
    if (image_ok) {
        uart_send_str("app: present\r\n");
    } else {
        uart_send_str("app: empty\r\n");
    }
    uart_send_str("waiting 20s for serial firmware...\r\n");

    uint32_t deadline = g_ms + BL_BOOT_WAIT_MS;
    uint32_t led_deadline = g_ms + BL_LED_INTERVAL_MS;
    uint8_t led_on = 0;
    int auto_jump = 1;

    while (1) {
        bl_frame_t frame;
        if (bl_proto_poll(&frame, g_ms)) {
            auto_jump = 0;
            handle_result_t result = handle_frame(&frame);
            if (result == HANDLE_JUMP_APP) {
                jump_to_app();
            } else if (result == HANDLE_RESET) {
                NVIC_SystemReset();
            }
        }

        if ((int32_t)(g_ms - led_deadline) >= 0) {
            led_deadline = g_ms + BL_LED_INTERVAL_MS;
            led_on = !led_on;
            GPIO_WriteBit(BL_LED_PORT, BL_LED_PIN, led_on ? Bit_SET : Bit_RESET);
        }

        if (auto_jump && (int32_t)(g_ms - deadline) >= 0) {
            if (image_ok) {
                uart_send_str("timeout, jump to app\r\n");
                jump_to_app();
            }
            uart_send_str("timeout, no app, stay in bootloader\r\n");
            auto_jump = 0;
        }
    }
}
