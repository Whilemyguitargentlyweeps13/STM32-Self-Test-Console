#ifndef APP_H
#define APP_H
#include <stdint.h>

/* call from main.c */
void app_init(void);
void app_loop(void);

/* called BY the UART driver (uart_hal.c or uart_reg.c) */
void app_rx_byte(uint8_t b);
void app_uart_err(void);
void app_isr_cycles(uint32_t cyc);

/* implemented BY the UART driver - build exactly one of the two files */
void uart_start(void);
void uart_tx(const uint8_t *p, uint16_t n);

#endif