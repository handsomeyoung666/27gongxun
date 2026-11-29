#include "bsp_m8010.h"

#include <stdbool.h>
#include <math.h>
#include <stddef.h>

enum {
    M8010_TX_SIZE = 17,
    M8010_RX_SIZE = 16,
    M8010_MODE_STOP = 0,
    M8010_MODE_FOC = 1,
    M8010_IO_TIMEOUT_MS = 3,
    M8010_FEEDBACK_MAX_AGE_MS = 50
};

/* GO-M8010-6 的位置计数每转 32768，转子到输出轴减速比为 6.33。 */
#define M8010_COUNTS_PER_OUTPUT_DEG (32768.0 * 6.33 / 360.0)
#define M8010_MAX_GAIN 25.599f

static UART_HandleTypeDef *port;
static bsp_m8010_config_t settings;
static uint8_t reply[M8010_RX_SIZE];

static int32_t zero_counts;
static int32_t measured_counts;
static uint32_t feedback_ms;
static bool feedback_valid;

static float target_deg;
static float command_deg;
static uint32_t command_ms;
static bool target_pending;
static bool position_active;

/* 宇树串口协议使用低位优先的 CRC-CCITT，初值 0。 */
static uint16_t frame_crc(const uint8_t *data, size_t length)
{
    uint16_t crc = 0U;
    for (size_t i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            const uint16_t polynomial = (crc & 1U) ? 0x8408U : 0U;
            crc = (uint16_t)((crc >> 1) ^ polynomial);
        }
    }
    return crc;
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void encode_command(uint8_t *frame, uint8_t mode, int32_t counts)
{
    frame[0] = 0xFEU;
    frame[1] = 0xEEU;
    frame[2] = (uint8_t)(settings.id | (mode << 4));

    const uint32_t raw = (uint32_t)counts;
    frame[7] = (uint8_t)raw;
    frame[8] = (uint8_t)(raw >> 8);
    frame[9] = (uint8_t)(raw >> 16);
    frame[10] = (uint8_t)(raw >> 24);
    if (mode == M8010_MODE_FOC) {
        write_u16(&frame[11], (uint16_t)(settings.kp * 1280.0f));
        write_u16(&frame[13], (uint16_t)(settings.kd * 1280.0f));
    }
    write_u16(&frame[15], frame_crc(frame, 15U));
}

static platform_err_t decode_feedback(int32_t *counts)
{
    const uint16_t crc = (uint16_t)(reply[14] | ((uint16_t)reply[15] << 8));
    if (reply[0] != 0xFDU || reply[1] != 0xEEU ||
        (reply[2] & 0x0FU) != settings.id || frame_crc(reply, 14U) != crc) {
        return PLATFORM_ERR_FAIL;
    }
    if ((reply[12] & 0x07U) != 0U) {
        return PLATFORM_ERR_FAIL;
    }

    const uint32_t raw = (uint32_t)reply[7] | ((uint32_t)reply[8] << 8) |
                         ((uint32_t)reply[9] << 16) | ((uint32_t)reply[10] << 24);
    *counts = raw <= INT32_MAX ? (int32_t)raw : (int32_t)((int64_t)raw - INT64_C(4294967296));
    return PLATFORM_ERR_OK;
}

static platform_err_t exchange(uint8_t mode, int32_t target, int32_t *position)
{
    uint8_t tx[M8010_TX_SIZE] = {0};
    encode_command(tx, mode, target);

    /* 自动方向收发器在最后一位后自行接收，发送前先挂好 RX DMA。 */
    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(port, reply, sizeof(reply));
    if (status != HAL_OK) {
        return status == HAL_BUSY ? PLATFORM_ERR_BUSY : PLATFORM_ERR_FAIL;
    }
    status = HAL_UART_Transmit(port, tx, sizeof(tx), M8010_IO_TIMEOUT_MS);
    if (status != HAL_OK) {
        (void)HAL_UART_AbortReceive(port);
        return status == HAL_TIMEOUT ? PLATFORM_ERR_TIMEOUT : PLATFORM_ERR_FAIL;
    }

    const uint32_t start_ms = HAL_GetTick();
    while (port->RxState != HAL_UART_STATE_READY) {
        if (HAL_GetTick() - start_ms >= M8010_IO_TIMEOUT_MS) {
            (void)HAL_UART_AbortReceive(port);
            return PLATFORM_ERR_TIMEOUT;
        }
    }
    if (HAL_UART_GetError(port) != HAL_UART_ERROR_NONE) {
        (void)HAL_UART_AbortReceive(port);
        return PLATFORM_ERR_FAIL;
    }

    return decode_feedback(position);
}

static bool feedback_fresh(uint32_t now)
{
    return feedback_valid && now - feedback_ms < M8010_FEEDBACK_MAX_AGE_MS;
}

static float measured_angle(void)
{
    const int64_t offset = (int64_t)measured_counts - zero_counts;
    return (float)(offset * settings.direction / M8010_COUNTS_PER_OUTPUT_DEG);
}

static bool target_counts(float angle_deg, int32_t *counts)
{
    const double raw = zero_counts +
                       (double)angle_deg * settings.direction * M8010_COUNTS_PER_OUTPUT_DEG;
    if (raw < INT32_MIN || raw > INT32_MAX) {
        return false;
    }
    *counts = (int32_t)llround(raw);
    return true;
}

static void cancel_target(void)
{
    target_pending = false;
    position_active = false;
}

platform_err_t bsp_m8010_init(UART_HandleTypeDef *uart, const bsp_m8010_config_t *config)
{
    if (port != NULL) {
        return PLATFORM_ERR_ALREADY_INIT;
    }
    if (uart == NULL || config == NULL || uart->hdmarx == NULL ||
        uart->hdmarx->Init.Mode != DMA_NORMAL || uart->Init.BaudRate != 4000000U ||
        uart->Init.WordLength != UART_WORDLENGTH_8B || uart->Init.StopBits != UART_STOPBITS_1 ||
        uart->Init.Parity != UART_PARITY_NONE || uart->Init.Mode != UART_MODE_TX_RX ||
        uart->Init.HwFlowCtl != UART_HWCONTROL_NONE) {
        return PLATFORM_ERR_PARAM;
    }
    if (config->id > 14U || (config->direction != 1 && config->direction != -1) ||
        !isfinite(config->min_angle_deg) || !isfinite(config->max_angle_deg) ||
        config->min_angle_deg > 0.0f || config->max_angle_deg < 0.0f ||
        config->min_angle_deg >= config->max_angle_deg ||
        !isfinite(config->max_command_deg_s) || config->max_command_deg_s <= 0.0f ||
        !isfinite(config->kp) || config->kp < 1.0f / 1280.0f || config->kp > M8010_MAX_GAIN ||
        !isfinite(config->kd) || config->kd < 0.0f || config->kd > M8010_MAX_GAIN) {
        return PLATFORM_ERR_PARAM;
    }

    port = uart;
    settings = *config;
    const platform_err_t result = exchange(M8010_MODE_STOP, 0, &measured_counts);
    if (result != PLATFORM_ERR_OK) {
        port = NULL;
        return result;
    }

    zero_counts = measured_counts;
    feedback_ms = HAL_GetTick();
    feedback_valid = true;
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_m8010_poll(void)
{
    if (port == NULL) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    const uint32_t now = HAL_GetTick();
    const bool expired = target_pending && !feedback_fresh(now);
    if (expired) {
        cancel_target();
    }

    uint8_t mode = M8010_MODE_STOP;
    int32_t counts = 0;
    if (target_pending) {
        mode = M8010_MODE_FOC;
        if (!position_active) {
            /* 首帧直接使用实测计数，避免使能瞬间发生位置阶跃。 */
            counts = measured_counts;
            command_deg = measured_angle();
        } else {
            const float step = settings.max_command_deg_s * ((now - command_ms) * 0.001f);
            const float delta = target_deg - command_deg;
            command_deg += fmaxf(-step, fminf(delta, step));
            if (!target_counts(command_deg, &counts)) {
                cancel_target();
                return PLATFORM_ERR_FAIL;
            }
        }
    }

    const platform_err_t result = exchange(mode, counts, &measured_counts);
    if (result != PLATFORM_ERR_OK) {
        cancel_target();
        feedback_valid = false;
        return result;
    }

    feedback_ms = HAL_GetTick();
    feedback_valid = true;
    position_active = target_pending;
    command_ms = now;
    return expired ? PLATFORM_ERR_TIMEOUT : PLATFORM_ERR_OK;
}

platform_err_t bsp_m8010_get_angle_deg(float *angle_deg)
{
    if (angle_deg == NULL) {
        return PLATFORM_ERR_PARAM;
    }
    if (port == NULL) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (!feedback_fresh(HAL_GetTick())) {
        return PLATFORM_ERR_TIMEOUT;
    }

    *angle_deg = measured_angle();
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_m8010_set_target_angle_deg(float angle_deg)
{
    if (port == NULL) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    int32_t counts;
    if (!isfinite(angle_deg) || angle_deg < settings.min_angle_deg ||
        angle_deg > settings.max_angle_deg || !target_counts(angle_deg, &counts)) {
        return PLATFORM_ERR_PARAM;
    }
    if (!feedback_fresh(HAL_GetTick())) {
        return PLATFORM_ERR_TIMEOUT;
    }

    target_deg = angle_deg;
    target_pending = true;
    return PLATFORM_ERR_OK;
}
