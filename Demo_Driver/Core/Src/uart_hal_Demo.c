/* HAL-backed USART2 driver. Build this OR uart_reg.c, never both.
 * The IRQ handler stays in the generated stm32f4xx_it.c; its USER CODE blocks call
 * app_isr_cycles() (see the instructions).
#include "main.h"
#include "app.h"

extern UART_HandleTypeDef huart2;
static uint8_t rxb;

void uart_start(void)
{
    HAL_UART_Receive_IT(&huart2, &rxb, 1);
}

void uart_tx(const uint8_t *p, uint16_t n)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)p, n, 200);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == USART2) {
        app_rx_byte(rxb);
        HAL_UART_Receive_IT(&huart2, &rxb, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
    if (h->Instance == USART2) {
        app_uart_err();
        HAL_UART_Receive_IT(&huart2, &rxb, 1);
    }
}
*/
