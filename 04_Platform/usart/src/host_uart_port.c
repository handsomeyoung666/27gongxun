/**
 * @file
 * @brief 将上位机串口中断接收交给应用任务
 */
#include "host_uart_port.h"

#include "board_host_config.h"
#include "usart.h"

#define HOST_RX_CAPACITY 512U

static UART_HandleTypeDef *const port = &BOARD_HOST_UART_HANDLE;
static volatile uint8_t rx_queue[HOST_RX_CAPACITY];
static volatile unsigned head, tail;
static volatile bool rx_fault = true;
static uint8_t received;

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

/**
 * @brief 缓存收到的字节并继续接收
 * @param uart 触发接收完成的串口句柄
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != port || rx_fault || uart->ErrorCode != HAL_UART_ERROR_NONE) {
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
