/* Test-only RS-485 motor, reached position and fault injection. */
#include "usart.h"
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

static DMA_HandleTypeDef dma = {.Init.Mode = DMA_NORMAL};
UART_HandleTypeDef huart5 = {
    .hdmarx = &dma,
    .Init = {4000000, UART_WORDLENGTH_8B, UART_STOPBITS_1, UART_PARITY_NONE,
             UART_MODE_TX_RX, UART_HWCONTROL_NONE},
    .RxState = HAL_UART_STATE_READY
};

int32_t test_r_counts = -23456;
int32_t test_r_target;
int16_t test_r_speed;
unsigned test_r_mode, test_r_kp, test_r_kd, test_r_fault, test_r_bad_crc, test_r_timeout;
bool test_r_follow = true;
static uint8_t *rx;

static uint16_t checksum(const uint8_t *buf, size_t count)
{
    uint16_t crc = 0U;
    while (count--) {
        crc ^= *buf++;
        for (unsigned i = 0U; i < 8U; ++i) {
            crc = (uint16_t)((crc >> 1) ^ ((crc & 1U) ? 0x8408U : 0U));
        }
    }
    return crc;
}

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *port, uint8_t *buffer, uint16_t length)
{
    if (length != 16U || port != &huart5 || port->RxState != HAL_UART_STATE_READY) {
        return HAL_ERROR;
    }
    rx = buffer;
    port->RxState = HAL_UART_STATE_BUSY_RX;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *port, const uint8_t *buffer,
                                   uint16_t length, uint32_t timeout)
{
    (void)timeout;
    if (length != 17U || !rx || buffer[0] != 0xFEU || buffer[1] != 0xEEU ||
        (buffer[2] & 15U) != 0U || checksum(buffer, 15) != (buffer[15] | (buffer[16] << 8))) {
        return HAL_ERROR;
    }
    test_r_mode = buffer[2] >> 4;
    if (test_r_mode == 1U) {
        const uint32_t raw = (uint32_t)buffer[7] | ((uint32_t)buffer[8] << 8) |
                             ((uint32_t)buffer[9] << 16) | ((uint32_t)buffer[10] << 24);
        memcpy(&test_r_target, &raw, sizeof(raw));
        test_r_kp = buffer[11] | (buffer[12] << 8);
        test_r_kd = buffer[13] | (buffer[14] << 8);
        if (test_r_follow) {
            test_r_counts = test_r_target;
        }
    }

    if (test_r_timeout) {
        return HAL_TIMEOUT;
    }
    memset(rx, 0, 16U);
    rx[0] = 0xFDU;
    rx[1] = 0xEEU;
    rx[2] = buffer[2];
    rx[5] = (uint8_t)test_r_speed;
    rx[6] = (uint8_t)((uint16_t)test_r_speed >> 8);
    for (unsigned i = 0; i < 4; ++i) {
        rx[7 + i] = (uint8_t)((uint32_t)test_r_counts >> (8 * i));
    }
    rx[12] = (uint8_t)test_r_fault;
    const uint16_t crc = checksum(rx, 14) ^ (test_r_bad_crc ? 1U : 0U);
    rx[14] = (uint8_t)crc;
    rx[15] = (uint8_t)(crc >> 8);
    rx = NULL;
    port->RxState = HAL_UART_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *port)
{
    rx = NULL;
    port->RxState = HAL_UART_STATE_READY;
    return HAL_OK;
}

uint32_t HAL_UART_GetError(const UART_HandleTypeDef *port)
{
    (void)port;
    return HAL_UART_ERROR_NONE;
}
