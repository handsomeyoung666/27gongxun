#include "sts3032_uart_port.h"
#include <string.h>

static uint8_t s_rx[STS3032_UART_RX_CAPACITY];
static uint8_t s_tx[STS3032_UART_TX_CAPACITY];
static volatile uint8_t s_active;
static volatile uint8_t s_failed;
static volatile uint32_t s_error;
static volatile sts3032_uart_stage_t s_stage;
static uint16_t s_consumed;

/* UART/DMA IRQ can preempt the polling owner; never lose an ISR error bit. */
static void error_add(uint32_t error)
{
    (void)__atomic_fetch_or(&s_error, error, __ATOMIC_RELAXED);
}

/* Mask only this transport's IRQs. DMA abort may wait on the HAL tick, so
 * global interrupts and the RTOS/tick remain enabled. Synchronous abort plus
 * clearing peripheral flags/NVIC pending IRQs prevents a previous TC callback
 * from switching the direction of a newly started transaction. */
static uint32_t irq_mask(void)
{
    uint32_t enabled = NVIC_GetEnableIRQ(USART1_IRQn)
        | (NVIC_GetEnableIRQ(DMA2_Stream2_IRQn) << 1U)
        | (NVIC_GetEnableIRQ(DMA2_Stream7_IRQn) << 2U);
    HAL_NVIC_DisableIRQ(USART1_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream2_IRQn);
    HAL_NVIC_DisableIRQ(DMA2_Stream7_IRQn);
    __DSB();
    __ISB();
    return enabled;
}

static void irq_restore(uint32_t enabled)
{
    if ((enabled & 1U) != 0U) HAL_NVIC_EnableIRQ(USART1_IRQn);
    if ((enabled & 2U) != 0U) HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
    if ((enabled & 4U) != 0U) HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
}

static void clear_pending(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FLAG(&huart1, UART_FLAG_TC);
    if (huart1.hdmarx != NULL) {
        __HAL_DMA_CLEAR_FLAG(huart1.hdmarx,
            __HAL_DMA_GET_TC_FLAG_INDEX(huart1.hdmarx)
            | __HAL_DMA_GET_HT_FLAG_INDEX(huart1.hdmarx)
            | __HAL_DMA_GET_TE_FLAG_INDEX(huart1.hdmarx)
            | __HAL_DMA_GET_DME_FLAG_INDEX(huart1.hdmarx)
            | __HAL_DMA_GET_FE_FLAG_INDEX(huart1.hdmarx));
    }
    if (huart1.hdmatx != NULL) {
        __HAL_DMA_CLEAR_FLAG(huart1.hdmatx,
            __HAL_DMA_GET_TC_FLAG_INDEX(huart1.hdmatx)
            | __HAL_DMA_GET_HT_FLAG_INDEX(huart1.hdmatx)
            | __HAL_DMA_GET_TE_FLAG_INDEX(huart1.hdmatx)
            | __HAL_DMA_GET_DME_FLAG_INDEX(huart1.hdmatx)
            | __HAL_DMA_GET_FE_FLAG_INDEX(huart1.hdmatx));
    }
    HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream2_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream7_IRQn);
}

static platform_err_t hal_result(HAL_StatusTypeDef result)
{
    if (result == HAL_OK) return PLATFORM_ERR_OK;
    if (result == HAL_BUSY) return PLATFORM_ERR_BUSY;
    if (result == HAL_TIMEOUT) return PLATFORM_ERR_TIMEOUT;
    return PLATFORM_ERR_FAIL;
}

void sts3032_uart_abort(void)
{
    uint32_t enabled = irq_mask();
    HAL_StatusTypeDef status;
    /* Invalidate before cancelling hardware. Late callbacks are ignored. */
    s_active = 0U;
    error_add(huart1.ErrorCode);
    status = HAL_UART_Abort(&huart1);
    error_add(huart1.ErrorCode);
    if (status != HAL_OK) {
        error_add(HAL_UART_ERROR_DMA);
        s_failed = 1U;
    }
    clear_pending();
    if (HAL_HalfDuplex_EnableReceiver(&huart1) != HAL_OK) s_failed = 1U;
    s_consumed = 0U;
    /* Keep error and failure stage readable after abort for BSP diagnostics. */
    irq_restore(enabled);
}

platform_err_t sts3032_uart_start(const uint8_t *tx, uint16_t len)
{
    uint32_t enabled;
    HAL_StatusTypeDef status;
    if (tx == NULL || len == 0U || len > STS3032_UART_TX_CAPACITY) return PLATFORM_ERR_PARAM;
    if (huart1.hdmarx == NULL || huart1.hdmatx == NULL) return PLATFORM_ERR_NOT_SUPPORTED;
    if (s_active != 0U) return PLATFORM_ERR_BUSY;
    enabled = irq_mask();
    /* Even if a caller starts after an inactive callback, clear all prior IO. */
    status = HAL_UART_Abort(&huart1);
    clear_pending();
    s_error = huart1.ErrorCode;
    s_failed = 0U;
    s_consumed = 0U;
    s_stage = STS3032_UART_TX_ENABLE;
    if (status != HAL_OK) goto failed;
    memcpy(s_tx, tx, len);
    status = HAL_HalfDuplex_EnableTransmitter(&huart1);
    if (status != HAL_OK) goto failed;
    /* RE is disabled: preload RX DMA before transmitting, without receiving
     * our own request. HAL TC callback enables RE after the last stop bit. */
    s_stage = STS3032_UART_RX_ARM;
    status = HAL_UART_Receive_DMA(&huart1, s_rx, STS3032_UART_RX_CAPACITY);
    if (status != HAL_OK) goto failed;
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
    s_stage = STS3032_UART_TX;
    s_active = 1U;
    status = HAL_UART_Transmit_DMA(&huart1, s_tx, len);
    if (status != HAL_OK) goto failed;
    __HAL_DMA_DISABLE_IT(huart1.hdmatx, DMA_IT_HT);
    irq_restore(enabled);
    return PLATFORM_ERR_OK;
failed:
    error_add(huart1.ErrorCode);
    s_failed = 1U;
    s_active = 0U;
    /* Preserve the initiating stage/result; abort only cleans up partial arm. */
    (void)HAL_UART_Abort(&huart1);
    clear_pending();
    (void)HAL_HalfDuplex_EnableReceiver(&huart1);
    irq_restore(enabled);
    return hal_result(status);
}

uint32_t sts3032_uart_error(void)
{
    if (s_active != 0U) {
        error_add(huart1.ErrorCode);
        if (s_error != 0U) s_failed = 1U;
    }
    return s_error;
}

sts3032_uart_stage_t sts3032_uart_stage(void) { return s_stage; }

platform_err_t sts3032_uart_tx_status(void)
{
    if (sts3032_uart_error() != 0U || s_failed != 0U) return PLATFORM_ERR_FAIL;
    if (s_active == 0U) return PLATFORM_ERR_NOT_INITIALIZED;
    return s_stage == STS3032_UART_RX ? PLATFORM_ERR_OK : PLATFORM_ERR_BUSY;
}

platform_err_t sts3032_uart_read(uint8_t *out, uint16_t capacity, uint16_t *received)
{
    uint32_t remaining;
    uint16_t produced, available;
    if (received == NULL) return PLATFORM_ERR_PARAM;
    *received = 0U;
    if (out == NULL || capacity == 0U) return PLATFORM_ERR_PARAM;
    if (sts3032_uart_error() != 0U || s_failed != 0U) return PLATFORM_ERR_FAIL;
    if (s_active == 0U) return PLATFORM_ERR_NOT_INITIALIZED;
    if (s_stage != STS3032_UART_RX) return PLATFORM_ERR_BUSY;
    remaining = __HAL_DMA_GET_COUNTER(huart1.hdmarx);
    if (remaining == 0U || remaining > STS3032_UART_RX_CAPACITY) {
        error_add(STS3032_UART_ERROR_OVERFLOW);
        s_failed = 1U;
        return PLATFORM_ERR_FAIL;
    }
    produced = (uint16_t)(STS3032_UART_RX_CAPACITY - remaining);
    if (produced < s_consumed) {
        error_add(STS3032_UART_ERROR_OVERFLOW);
        s_failed = 1U;
        return PLATFORM_ERR_FAIL;
    }
    __DMB(); /* NDTR advancement precedes reading the bytes written by DMA. */
    available = (uint16_t)(produced - s_consumed);
    if (available > capacity) available = capacity;
    memcpy(out, &s_rx[s_consumed], available);
    if (sts3032_uart_error() != 0U || s_failed != 0U
        || __HAL_DMA_GET_COUNTER(huart1.hdmarx) == 0U) {
        if (__HAL_DMA_GET_COUNTER(huart1.hdmarx) == 0U) error_add(STS3032_UART_ERROR_OVERFLOW);
        s_failed = 1U;
        return PLATFORM_ERR_FAIL;
    }
    s_consumed = (uint16_t)(s_consumed + available);
    *received = available;
    return PLATFORM_ERR_OK;
}

void sts3032_uart_tx_complete(UART_HandleTypeDef *huart)
{
    if (huart != &huart1 || s_active == 0U || s_failed != 0U || s_stage != STS3032_UART_TX) return;
    s_stage = STS3032_UART_RX_ENABLE;
    if (HAL_HalfDuplex_EnableReceiver(huart) != HAL_OK) {
        error_add(huart->ErrorCode);
        s_failed = 1U;
        return;
    }
    s_stage = STS3032_UART_RX;
}

void sts3032_uart_rx_complete(UART_HandleTypeDef *huart)
{
    if (huart == &huart1 && s_active != 0U) {
        error_add(STS3032_UART_ERROR_OVERFLOW);
        s_failed = 1U;
    }
}

void sts3032_uart_error_callback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1 && s_active != 0U) {
        error_add(huart->ErrorCode);
        s_failed = 1U;
    }
}
