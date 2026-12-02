#include "bsp_qr.h"

#include "board_qr_hmi_config.h"
#include "usart.h"

#define QR_FRAME_SIZE (BSP_QR_GROUP_COUNT * (BSP_QR_GROUP_DIGITS + 1U) - 1U)

static UART_HandleTypeDef *const port = &BOARD_QR_UART_HANDLE;
static uint8_t received;
static uint8_t frame_size;
static uint32_t last_rx_ms;
static char frame[QR_FRAME_SIZE];
static bsp_qr_code_t latest;
/* The task copies the mailbox with interrupts masked. */
static volatile bool ready;
static volatile bool started;
static volatile bool rx_fault;

static void parse_byte(uint8_t byte, uint32_t now)
{
    if (now - last_rx_ms >= BOARD_QR_RX_GAP_MS) {
        frame_size = 0U;
    }
    last_rx_ms = now;

    const bool digit = byte >= '0' && byte <= '9';
    const bool separator = frame_size % (BSP_QR_GROUP_DIGITS + 1U) == BSP_QR_GROUP_DIGITS;
    if (separator ? byte != '+' : !digit) {
        frame_size = 0U;
        if (!digit) {
            return;
        }
    }

    frame[frame_size++] = (char)byte;
    if (frame_size == QR_FRAME_SIZE) {
        for (unsigned i = 0U; i < BSP_QR_GROUP_COUNT; ++i) {
            for (unsigned j = 0U; j < BSP_QR_GROUP_DIGITS; ++j) {
                latest.group[i][j] = frame[i * (BSP_QR_GROUP_DIGITS + 1U) + j];
            }
            latest.group[i][BSP_QR_GROUP_DIGITS] = '\0';
        }
        ready = true;
        frame_size = 0U;
    }
}

platform_err_t bsp_qr_start(void)
{
    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef status = HAL_OK;
    if (!started || rx_fault) {
        if (rx_fault) {
            (void)HAL_UART_AbortReceive(port);
        }
        __HAL_UART_CLEAR_OREFLAG(port);
        frame_size = 0U;
        status = HAL_UART_Receive_IT(port, &received, 1U);
        rx_fault = status != HAL_OK;
        if (!rx_fault) {
            started = true;
        }
    }
    __set_PRIMASK(saved);
    if (status == HAL_BUSY) {
        return PLATFORM_ERR_BUSY;
    }
    return status == HAL_OK ? PLATFORM_ERR_OK : PLATFORM_ERR_FAIL;
}

bool bsp_qr_read(bsp_qr_code_t *out)
{
    if (out == NULL) {
        return false;
    }
    if (started && rx_fault) {
        (void)bsp_qr_start();
    }

    const uint32_t saved = __get_PRIMASK();
    __disable_irq();
    const bool available = ready;
    if (available) {
        *out = latest;
        ready = false;
    }
    __set_PRIMASK(saved);
    return available;
}

void bsp_qr_on_rx_complete(UART_HandleTypeDef *uart)
{
    if (uart != port || !started || rx_fault || uart->ErrorCode != HAL_UART_ERROR_NONE) {
        return;
    }
    parse_byte(received, HAL_GetTick());
    rx_fault = HAL_UART_Receive_IT(port, &received, 1U) != HAL_OK;
}

void bsp_qr_on_error(UART_HandleTypeDef *uart)
{
    if (uart == port && started) {
        rx_fault = true;
    }
}
