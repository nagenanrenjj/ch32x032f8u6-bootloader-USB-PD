#include "ch32x035.h"
#include "boot_config.h"
#include "uart.h"

#ifdef __PIO_BUILD_FREERTOS__
#include "FreeRTOS.h"
#endif

#define UART_RX_BUF_SIZE 512u
#define UART_RX_BUF_MASK (UART_RX_BUF_SIZE - 1u)

static uint8_t rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static void rx_push(uint8_t b)
{
    uint16_t next = (uint16_t)((rx_head + 1u) & UART_RX_BUF_MASK);
    if (next != rx_tail) {
        rx_buf[rx_head] = b;
        rx_head = next;
    }
}

#if defined(BL_UART_USE_USART2)
#define BL_UART                 USART2
#define BL_UART_IRQn            USART2_IRQn
#define BL_UART_IRQHandler      USART2_IRQHandler
#define BL_UART_APB1_CLK        RCC_APB1Periph_USART2
#define BL_UART_TX_GPIO         GPIOA
#define BL_UART_TX_PIN          GPIO_Pin_2
#define BL_UART_RX_GPIO         GPIOA
#define BL_UART_RX_PIN          GPIO_Pin_3
#define BL_UART_GPIO_APB2_CLK   RCC_APB2Periph_GPIOA
#else
#error "Select a UART in boot_config.h"
#endif

void uart_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef usart = {0};

    RCC_APB2PeriphClockCmd(BL_UART_GPIO_APB2_CLK | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(BL_UART_APB1_CLK, ENABLE);

    gpio.GPIO_Pin = BL_UART_TX_PIN;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(BL_UART_TX_GPIO, &gpio);

    gpio.GPIO_Pin = BL_UART_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(BL_UART_RX_GPIO, &gpio);

    rx_head = 0;
    rx_tail = 0;

    usart.USART_BaudRate = BL_UART_BAUDRATE;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(BL_UART, &usart);

    USART_ITConfig(BL_UART, USART_IT_RXNE, ENABLE);
    NVIC_EnableIRQ(BL_UART_IRQn);
    USART_Cmd(BL_UART, ENABLE);
}

void uart_deinit(void)
{
    USART_ITConfig(BL_UART, USART_IT_RXNE, DISABLE);
    USART_Cmd(BL_UART, DISABLE);
    NVIC_DisableIRQ(BL_UART_IRQn);
    NVIC_ClearPendingIRQ(BL_UART_IRQn);
    RCC_APB1PeriphClockCmd(BL_UART_APB1_CLK, DISABLE);

    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin = BL_UART_TX_PIN | BL_UART_RX_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(BL_UART_TX_GPIO, &gpio);
}

void uart_send_byte(uint8_t b)
{
    while ((BL_UART->STATR & USART_FLAG_TXE) == 0) {
    }
    BL_UART->DATAR = b;
}

void uart_send(const uint8_t *data, uint32_t len)
{
    while (len--) {
        uart_send_byte(*data++);
    }
    while ((BL_UART->STATR & USART_FLAG_TC) == 0) {
    }
}

void uart_send_str(const char *s)
{
    if (*s == 0) {
        return;
    }
    while (*s) {
        uart_send_byte((uint8_t)*s++);
    }
    while ((BL_UART->STATR & USART_FLAG_TC) == 0) {
    }
}

int uart_read_byte(uint8_t *b)
{
    if (rx_head == rx_tail) {
        return 0;
    }
    *b = rx_buf[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1u) & UART_RX_BUF_MASK);
    return 1;
}

static void uart_irq_handler_body(void)
{
    uint16_t stat = BL_UART->STATR;
    if (stat & USART_FLAG_RXNE) {
        rx_push((uint8_t)(BL_UART->DATAR & 0xFFu));
    } else if (stat & (USART_FLAG_ORE | USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE)) {
        (void)BL_UART->DATAR;
    }
}

#ifdef __PIO_BUILD_FREERTOS__
INT_STACK_IRQ_HANDLER(BL_UART_IRQHandler)
{
    uart_irq_handler_body();
}
#else
void BL_UART_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void BL_UART_IRQHandler(void)
{
    uart_irq_handler_body();
}
#endif
