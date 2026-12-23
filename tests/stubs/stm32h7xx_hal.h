/* Host stand-in for the few HAL names gps_port_uart.c uses. */
#ifndef STUB_STM32H7XX_HAL_H
#define STUB_STM32H7XX_HAL_H
#include <stdint.h>
typedef struct { int unused; } UART_HandleTypeDef;
#define HAL_OK 0
static inline int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *b, uint16_t n)
{
    (void)h; (void)b; (void)n;
    return HAL_OK;
}
#define __HAL_UART_CLEAR_OREFLAG(h) ((void)(h))
#endif
