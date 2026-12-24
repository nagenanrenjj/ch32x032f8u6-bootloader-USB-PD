#include "ch32x035.h"
#include "debug.h"
#include "boot_config.h"
#include "uart.h"
#include "app_boot.h"
#include "pd_sink.h"

#define APP_LED_PORT        GPIOB
#define APP_LED_PIN         GPIO_Pin_12
#define APP_CMD_BUF_SIZE    64u

static char cmd_buf[APP_CMD_BUF_SIZE];
static uint8_t cmd_len;

static void led_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    gpio.GPIO_Pin = APP_LED_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(APP_LED_PORT, &gpio);
    GPIO_WriteBit(APP_LED_PORT, APP_LED_PIN, Bit_RESET);
}

static void app_handle_rx(uint8_t b)
{
    app_boot_feed(b);

    if (b == '\r' || b == '\n') {
        if (cmd_len != 0u) {
            cmd_buf[cmd_len] = 0;
            uart_send_str("\r\n");
            pd_sink_cmd(cmd_buf);
            cmd_len = 0;
        }
        return;
    }
    if (b == 0x08u || b == 0x7Fu) {
        if (cmd_len != 0u) {
            cmd_len--;
            uart_send_str("\b \b");
        }
        return;
    }
    if (b >= 0x20u && b < 0x7Fu && cmd_len < APP_CMD_BUF_SIZE - 1u) {
        cmd_buf[cmd_len++] = (char)b;
        uart_send_byte(b);
    }
}

int main(void)
{
    uint8_t led_state = 0;

    SystemCoreClockUpdate();
    Delay_Init();
    led_init();
    uart_init();
    app_boot_init();
    pd_sink_init();

    uart_send_str("\r\n[APP] CH32X032 application running\r\n");
    uart_send_str("[APP] PD sink trigger ready, type 'help' for commands\r\n");
    uart_send_str("[APP] send " APP_BOOT_MAGIC " to enter bootloader\r\n");

    while (1) {
        uint8_t b;
        uint8_t want_led;

        while (uart_read_byte(&b)) {
            app_handle_rx(b);
        }

        pd_sink_task();

        want_led = pd_sink_output_above_5v();
        if (want_led != led_state) {
            led_state = want_led;
            GPIO_WriteBit(APP_LED_PORT, APP_LED_PIN,
                          led_state ? Bit_SET : Bit_RESET);
        }

        Delay_Ms(1);
    }
}
