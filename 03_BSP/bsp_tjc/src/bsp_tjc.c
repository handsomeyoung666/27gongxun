#include "bsp_tjc.h"

#include <stdio.h>
#include <string.h>
#include "board_qr_hmi_config.h"
#include "usart.h"

platform_err_t bsp_tjc_set_text(const char *object, const char *text)
{
    const char *object_chars = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_";
    if (object == NULL || object[0] == '\0' || text == NULL ||
        object[strspn(object, object_chars)] != '\0' ||
        text[strcspn(text, "\"\\\r\n\xFF")] != '\0') {
        return PLATFORM_ERR_PARAM;
    }

    /* Same wire format as the previous project's tjc_send_txt(). */
    uint8_t command[64];
    const int length = snprintf((char *)command, sizeof command - 2U,
                                "%s.txt=\"%s\"", object, text);
    if (length < 0 || (size_t)length > sizeof command - 3U) {
        return PLATFORM_ERR_PARAM;
    }
    memset(command + length, 0xFF, 3U);
    const HAL_StatusTypeDef status = HAL_UART_Transmit(
        &BOARD_TJC_UART_HANDLE, command, (uint16_t)(length + 3), BOARD_TJC_TX_TIMEOUT_MS);

    switch (status) {
    case HAL_OK:
        return PLATFORM_ERR_OK;
    case HAL_BUSY:
        return PLATFORM_ERR_BUSY;
    case HAL_TIMEOUT:
        return PLATFORM_ERR_TIMEOUT;
    default:
        return PLATFORM_ERR_FAIL;
    }
}
