#ifndef STS3032_UART_PORT_H
#define STS3032_UART_PORT_H

#include <stdint.h>
#include "platform_error.h"
#include "usart.h"

#define STS3032_UART_RX_CAPACITY 128U
#define STS3032_UART_TX_CAPACITY 32U
#define STS3032_UART_ERROR_OVERFLOW (1UL << 31)

typedef enum {
    STS3032_UART_IDLE = 0,
    STS3032_UART_TX_ENABLE,
    STS3032_UART_RX_ARM,
    STS3032_UART_TX,
    STS3032_UART_RX_ENABLE,
    STS3032_UART_RX
} sts3032_uart_stage_t;

/* Single owner: the BSP mutex serializes complete transactions. No boot IO. */
platform_err_t sts3032_uart_start(const uint8_t *tx, uint16_t len);
platform_err_t sts3032_uart_tx_status(void);
platform_err_t sts3032_uart_read(uint8_t *out, uint16_t capacity, uint16_t *received);
uint32_t sts3032_uart_error(void);
sts3032_uart_stage_t sts3032_uart_stage(void);
void sts3032_uart_abort(void);

/* Routed by the existing central HAL callbacks; ISR only, no RTOS calls. */
void sts3032_uart_tx_complete(UART_HandleTypeDef *huart);
void sts3032_uart_rx_complete(UART_HandleTypeDef *huart);
void sts3032_uart_error_callback(UART_HandleTypeDef *huart);
#endif
