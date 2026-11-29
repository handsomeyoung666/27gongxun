#ifndef TEST_M8010_HAL_H
#define TEST_M8010_HAL_H

#include <stdint.h>

enum {
    DMA_NORMAL,
    UART_WORDLENGTH_8B,
    UART_STOPBITS_1,
    UART_PARITY_NONE,
    UART_MODE_TX_RX,
    UART_HWCONTROL_NONE,
    HAL_UART_STATE_READY,
    HAL_UART_STATE_BUSY_RX
};
#define HAL_UART_ERROR_NONE 0U

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct {
    struct { uint32_t Mode; } Init;
} DMA_HandleTypeDef;
typedef struct {
    DMA_HandleTypeDef *hdmarx;
    struct {
        uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl;
    } Init;
    volatile uint32_t RxState;
} UART_HandleTypeDef;

uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *port, uint8_t *buffer, uint16_t length);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *port, const uint8_t *buffer,
                                   uint16_t length, uint32_t timeout);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *port);
uint32_t HAL_UART_GetError(const UART_HandleTypeDef *port);

#endif
