#ifndef UART_H
#define UART_H

#include <stdint.h>

void uart_init(void);
void uart_deinit(void);
void uart_send_byte(uint8_t b);
void uart_send(const uint8_t *data, uint32_t len);
void uart_send_str(const char *s);
int  uart_read_byte(uint8_t *b);

#endif
