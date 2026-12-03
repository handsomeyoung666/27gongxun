/**
 * @file
 * @brief 通过 UART 空闲事件和 DMA 完成事件接收 IMU 字节
 */
#include "imu_uart_port.h"
#include "bsp_qr.h"
#include "host_uart_port.h"
#include "sts3032_uart_port.h"

#include <string.h>
#include "usart.h"

#define IMU_RX_QUEUE_DEPTH 4U

static UART_HandleTypeDef *const imu_uart = &BOARD_IMU_UART_HANDLE;
static uint8_t dma_buffer[BOARD_IMU_RX_BUF_LEN];
static imu_uart_chunk_t queue[IMU_RX_QUEUE_DEPTH];
static volatile uint8_t head;
static volatile uint8_t tail;
static volatile uint8_t count;
static volatile bool started;
static volatile bool recovery_pending;
static uint32_t generation;

/**
 * @brief 启动一块普通模式 DMA 接收并关闭半传输事件
 * @return 启动结果
 */
static platform_err_t arm_rx(void)
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
        imu_uart, dma_buffer, sizeof dma_buffer);
    if (status == HAL_BUSY) {
        return PLATFORM_ERR_BUSY;
    }
    if (status != HAL_OK) {
        return PLATFORM_ERR_FAIL;
    }
    __HAL_DMA_DISABLE_IT(imu_uart->hdmarx, DMA_IT_HT);
    return PLATFORM_ERR_OK;
}

/**
 * @brief 丢弃队列并标记串口字节流断档
 */
static void discard_rx(void)
{
    head = 0U;
    tail = 0U;
    count = 0U;
    ++generation;
}

platform_err_t imu_uart_start(void)
{
    if (started) {
        return PLATFORM_ERR_OK;
    }
    if (imu_uart->hdmarx == NULL || imu_uart->hdmarx->Init.Mode != DMA_NORMAL) {
        return PLATFORM_ERR_NOT_SUPPORTED;
    }

    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const platform_err_t err = arm_rx();
    started = err == PLATFORM_ERR_OK;
    __set_PRIMASK(saved);
    return err;
}

platform_err_t imu_uart_write(const uint8_t *data, uint16_t size)
{
    if (!started) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (data == NULL || size == 0U) {
        return PLATFORM_ERR_PARAM;
    }
    const HAL_StatusTypeDef status = HAL_UART_Transmit(imu_uart, data, size, CFG_IMU_CONFIG_TX_TIMEOUT_MS);
    if (status == HAL_OK) {
        return PLATFORM_ERR_OK;
    }
    if (status == HAL_TIMEOUT) {
        return PLATFORM_ERR_TIMEOUT;
    }
    return status == HAL_BUSY ? PLATFORM_ERR_BUSY : PLATFORM_ERR_FAIL;
}

platform_err_t imu_uart_recover(void)
{
    if (!started) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (!recovery_pending) {
        return PLATFORM_ERR_OK;
    }
    if (HAL_UART_AbortReceive(imu_uart) != HAL_OK) {
        return PLATFORM_ERR_FAIL;
    }

    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const platform_err_t err = arm_rx();
    recovery_pending = err != PLATFORM_ERR_OK;
    __set_PRIMASK(saved);
    return err;
}

bool imu_uart_take(imu_uart_chunk_t *out)
{
    if (out == NULL) {
        return false;
    }

    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const bool ready = count != 0U;
    if (ready) {
        *out = queue[tail];
        tail = (tail + 1U) % IMU_RX_QUEUE_DEPTH;
        --count;
    }
    __set_PRIMASK(saved);
    return ready;
}

uint32_t imu_uart_now_ms(void)
{
    return HAL_GetTick();
}

/**
 * @brief 复制接收块后重新启动 DMA
 * @param uart 触发接收事件的串口
 * @param size 本次接收到的字节数
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart != imu_uart || !started || recovery_pending ||
        HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) {
        return;
    }

    if (size > sizeof dma_buffer) {
        discard_rx();
    } else if (size != 0U) {
        if (count == IMU_RX_QUEUE_DEPTH) {
            discard_rx();
        }
        imu_uart_chunk_t *chunk = &queue[head];
        memcpy(chunk->bytes, dma_buffer, size);
        chunk->size = size;
        chunk->received_ms = imu_uart_now_ms();
        chunk->generation = generation;
        head = (head + 1U) % IMU_RX_QUEUE_DEPTH;
        ++count;
    }

    if (arm_rx() != PLATFORM_ERR_OK) {
        discard_rx();
        recovery_pending = true;
    }
}

/**
 * @brief 标记串口错误并交由任务恢复接收
 * @param uart 触发错误事件的串口
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    sts3032_uart_error_callback(uart);
    host_uart_on_error(uart);
    bsp_qr_on_error(uart);
    if (uart == imu_uart && started) {
        discard_rx();
        recovery_pending = true;
    }
}
