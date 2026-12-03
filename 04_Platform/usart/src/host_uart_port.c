/**
 * @file
 * @brief 将上位机串口中断接收交给应用任务
 */
#include "host_uart_port.h"

#include "board_host_config.h"
#include "bsp_qr.h"
#include "sts3032_uart_port.h"
#include "usart.h"

#define HOST_RX_CAPACITY 512U

static UART_HandleTypeDef *const port = &BOARD_HOST_UART_HANDLE;
static volatile uint8_t rx_queue[HOST_RX_CAPACITY];
static volatile unsigned head, tail;
static volatile bool rx_fault = true;
static uint8_t received;
static bool log_pending;
static uint32_t log_started_ms;

bool host_uart_restart(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)HAL_UART_AbortReceive(port);
    __HAL_UART_CLEAR_OREFLAG(port);
    head = tail = 0U;
    rx_fault = HAL_UART_Receive_IT(port, &received, 1U) != HAL_OK;
    __set_PRIMASK(primask);
    return !rx_fault;
}

bool host_uart_faulted(void)
{
    return rx_fault;
}

bool host_uart_read(uint8_t *byte)
{
    if (rx_fault || tail == head) {
        return false;
    }
    *byte = rx_queue[tail];
    tail = (tail + 1U) % HOST_RX_CAPACITY;
    return true;
}

bool host_uart_write(const char *data, size_t size)
{
    return HAL_UART_Transmit(port, (const uint8_t *)data, (uint16_t)size,
                             BOARD_HOST_TX_TIMEOUT_MS) == HAL_OK;
}

bool host_uart_log_busy(void)
{
    if (log_pending && port->gState == HAL_UART_STATE_BUSY_TX) {
        if (HAL_GetTick() - log_started_ms < BOARD_HOST_LOG_TX_TIMEOUT_MS) {
            return true;
        }
        (void)HAL_UART_AbortTransmit(port);
    }
    log_pending = false;
    return false;
}

bool host_uart_start_log(const char *data, size_t size)
{
    if (log_pending || size == 0U || size > UINT16_MAX ||
        HAL_UART_Transmit_IT(port, (const uint8_t *)data, (uint16_t)size) != HAL_OK) {
        return false;
    }
    log_pending = true;
    log_started_ms = HAL_GetTick();
    return true;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    sts3032_uart_tx_complete(uart);
}

/**
 * @brief 缓存收到的字节并继续接收
 * @param uart 触发接收完成的串口句柄
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != port) {
        sts3032_uart_rx_complete(uart);
        bsp_qr_on_rx_complete(uart);
        return;
    }
    if (rx_fault || uart->ErrorCode != HAL_UART_ERROR_NONE) {
        return;
    }
    const unsigned next = (head + 1U) % HOST_RX_CAPACITY;
    if (next == tail) {
        rx_fault = true;
        return;
    }
    rx_queue[head] = received;
    head = next;
    rx_fault = HAL_UART_Receive_IT(port, &received, 1U) != HAL_OK;
}

void host_uart_on_error(UART_HandleTypeDef *uart)
{
    if (uart == port) {
        rx_fault = true;
    }
}
