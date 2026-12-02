#ifndef BSP_QR_H
#define BSP_QR_H

#include <stdbool.h>
#include "platform_error.h"
#include "stm32f4xx_hal.h"

#define BSP_QR_GROUP_COUNT 4U
#define BSP_QR_GROUP_DIGITS 3U

typedef struct {
    char group[BSP_QR_GROUP_COUNT][BSP_QR_GROUP_DIGITS + 1U];
} bsp_qr_code_t;

/* Call after CubeMX has initialized the scanner UART. */
platform_err_t bsp_qr_start(void);

/* Task context. Takes the latest complete scan once and services RX recovery. */
bool bsp_qr_read(bsp_qr_code_t *out);

/* Forward from the project's shared HAL callbacks. */
void bsp_qr_on_rx_complete(UART_HandleTypeDef *uart);
void bsp_qr_on_error(UART_HandleTypeDef *uart);

#endif
