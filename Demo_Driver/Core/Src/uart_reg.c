/*
 * uart_reg.c
 *
 *  Created on: Dec 3, 2026
 *      Author: Saina
 */


#include "main.h"
#include "app.h"

/*
 * This matches the current clock configuration:
 * SYSCLK = 84 MHz, APB1 = 42 MHz.
 * Update USART2_PCLK_HZ if you change the clock tree.
 */
#define USART2_PCLK_HZ       42000000u
#define USART2_BAUD          115200u
#define TX_TIMEOUT_CYCLES    (SystemCoreClock / 50u) /* 20 ms */

/*
 * DWT is enabled in app_init() before uart_start() is called.
 * A bounded wait prevents a stuck USART from hanging the app forever.
 */
static int wait_for_flag(uint32_t flag)
{
    uint32_t start = DWT->CYCCNT;

    while ((USART2->SR & flag) == 0u)
    {
        if ((uint32_t)(DWT->CYCCNT - start) >= TX_TIMEOUT_CYCLES)
        {
            app_uart_err();
            return 0;
        }
    }

    return 1;
}

void uart_start(void)
{
    /* Enable GPIOA and USART2 peripheral clocks. */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;

    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    /* PA2 and PA3 alternate-function mode. */
    GPIOA->MODER =
        (GPIOA->MODER & ~((3u << 4) | (3u << 6))) |
        (2u << 4) | (2u << 6);

    /* Push-pull output type. */
    GPIOA->OTYPER &= ~((1u << 2) | (1u << 3));

    /* Medium speed. */
    GPIOA->OSPEEDR =
        (GPIOA->OSPEEDR & ~((3u << 4) | (3u << 6))) |
        (1u << 4) | (1u << 6);

    /* No pull on TX; pull RX high while idle. */
    GPIOA->PUPDR =
        (GPIOA->PUPDR & ~((3u << 4) | (3u << 6))) |
        (1u << 6);

    /* PA2/PA3 use alternate function AF7 for USART2. */
    GPIOA->AFR[0] =
        (GPIOA->AFR[0] & ~((0xFu << 8) | (0xFu << 12))) |
        (7u << 8) | (7u << 12);

    /* Disable USART while configuring it for 8-N-1. */
    USART2->CR1 = 0u;
    USART2->CR2 = 0u;
    USART2->CR3 = 0u;

    /* With oversampling by 16, BRR is approximately PCLK / baud. */
    USART2->BRR =
        (USART2_PCLK_HZ + (USART2_BAUD / 2u)) / USART2_BAUD;

    /* Clear stale receive/error state (read SR followed by DR). */
    (void)USART2->SR;
    (void)USART2->DR;

    /* Enable interrupt on framing/noise/overrun errors. */
    USART2->CR3 = USART_CR3_EIE;

    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_SetPriority(USART2_IRQn, 5u);
    NVIC_EnableIRQ(USART2_IRQn);

    /* Enable USART, transmitter, receiver, and RX-not-empty interrupt. */
    USART2->CR1 =
        USART_CR1_UE |
        USART_CR1_TE |
        USART_CR1_RE |
        USART_CR1_RXNEIE;
}

/*
 * Called from USART2_IRQHandler().
 * The STM32F4 clears receive error flags by reading SR and then DR.
 */
void uart_irq_handler(void)
{
    uint32_t sr = USART2->SR;
    const uint32_t error_flags =
        USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;

    if ((sr & error_flags) != 0u)
    {
        (void)USART2->DR;
        app_uart_err();
        return; /* discard the byte associated with the error */
    }

    if ((sr & USART_SR_RXNE) != 0u)
    {
        uint8_t byte = (uint8_t)USART2->DR;
        app_rx_byte(byte);
    }
}

void uart_tx(const uint8_t *data, uint16_t length)
{
    if (data == NULL || length == 0u)
    {
        return;
    }

    for (uint16_t i = 0; i < length; ++i)
    {
        if (!wait_for_flag(USART_SR_TXE))
        {
            return;
        }

        USART2->DR = data[i];
    }

    /* Wait until the last byte has fully left the TX pin. */
    (void)wait_for_flag(USART_SR_TC);
}
