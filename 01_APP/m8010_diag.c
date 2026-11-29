#include "m8010_diag.h"

#include <math.h>
#include "usart.h"

#define R_POLL_MS 10U
#define R_SETTLE_MS 5000U
#define R_MAX_MOVE_MS 600000U
#define R_ANGLE_TOLERANCE_DEG 0.3f
#define R_SPEED_TOLERANCE_DEG_S 1.0f
#define R_LIMIT_MARGIN_DEG 0.01f
#define R_SETTLE_SAMPLES 3U

static m8010_diag_state_t state;
static platform_err_t stop_reason;
static uint32_t last_poll_ms;
static uint32_t move_started_ms;
static uint32_t move_timeout_ms;
static float lower_deg, upper_deg;
static unsigned settled_samples;

static void request_stop(platform_err_t reason)
{
    if (state.phase != M8010_DIAG_OFF) {
        state.phase = M8010_DIAG_STOPPING;
        state.error = stop_reason = reason;
    }
}

platform_err_t m8010_diag_open(uint8_t id, int8_t direction)
{
    if (m8010_diag_busy() || state.phase == M8010_DIAG_HOLDING) {
        return PLATFORM_ERR_BUSY;
    }
    if (id > 14U || (direction != 1 && direction != -1)) {
        return PLATFORM_ERR_PARAM;
    }
    const bool same_motor = state.phase != M8010_DIAG_OFF && state.id == id;
    const uint16_t kp = same_motor ? state.kp_x1000 : 1U;
    const uint16_t kd = same_motor ? state.kd_x1000 : 1U;
    if (state.phase != M8010_DIAG_OFF) {
        const platform_err_t result = bsp_m8010_close();
        if (result != PLATFORM_ERR_OK) {
            request_stop(result);
            return result;
        }
    }
    /* 此阶段仅发送停止并读取编码器。真正运动前由操作者提供工作行程。 */
    const bsp_m8010_config_t config = {
        .id = id, .direction = direction,
        .min_angle_deg = 0.0f, .max_angle_deg = 1.0f, .max_command_deg_s = 1.0f,
        .kp = kp / 1000.0f, .kd = kd / 1000.0f
    };
    const platform_err_t result = bsp_m8010_init(&huart5, &config);
    state = (m8010_diag_state_t){
        .phase = result == PLATFORM_ERR_OK ? M8010_DIAG_READY : M8010_DIAG_OFF,
        .error = result, .id = id, .direction = direction, .kp_x1000 = kp, .kd_x1000 = kd
    };
    last_poll_ms = HAL_GetTick();
    return result;
}

platform_err_t m8010_diag_gains(uint16_t kp_x1000, uint16_t kd_x1000)
{
    if (state.phase == M8010_DIAG_OFF) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (m8010_diag_busy()) {
        return PLATFORM_ERR_BUSY;
    }
    const platform_err_t result = bsp_m8010_set_gains(kp_x1000 / 1000.0f, kd_x1000 / 1000.0f);
    if (result == PLATFORM_ERR_OK) {
        state.kp_x1000 = kp_x1000;
        state.kd_x1000 = kd_x1000;
    }
    return result;
}

platform_err_t m8010_diag_move(float target, float min_deg, float max_deg, float rate_deg_s)
{
    if (state.phase == M8010_DIAG_OFF) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (m8010_diag_busy()) {
        return PLATFORM_ERR_BUSY;
    }
    bsp_m8010_feedback_t feedback;
    const platform_err_t read = bsp_m8010_get_feedback(&feedback);
    if (read != PLATFORM_ERR_OK) {
        return read;
    }
    if (feedback.motor_error != 0U || state.phase == M8010_DIAG_FAULT) {
        return PLATFORM_ERR_FAIL;
    }
    if (!isfinite(target) || !isfinite(rate_deg_s) || rate_deg_s <= 0.0f) {
        return PLATFORM_ERR_PARAM;
    }
    const float travel_ms = fabsf(target - feedback.angle_deg) * 1000.0f / rate_deg_s;
    if (travel_ms > R_MAX_MOVE_MS - R_SETTLE_MS) {
        return PLATFORM_ERR_PARAM;
    }
    const platform_err_t result = bsp_m8010_move(target, min_deg, max_deg, rate_deg_s);
    if (result == PLATFORM_ERR_OK) {
        state.target_deg = target;
        state.phase = M8010_DIAG_MOVING;
        state.error = PLATFORM_ERR_OK;
        lower_deg = min_deg;
        upper_deg = max_deg;
        settled_samples = 0U;
        move_started_ms = HAL_GetTick();
        move_timeout_ms = (uint32_t)ceilf(travel_ms) + R_SETTLE_MS;
    }
    return result;
}

void m8010_diag_stop(void)
{
    if (state.phase != M8010_DIAG_READY && state.phase != M8010_DIAG_STOPPING) {
        request_stop(PLATFORM_ERR_OK);
    }
}

bool m8010_diag_busy(void)
{
    return state.phase == M8010_DIAG_MOVING || state.phase == M8010_DIAG_STOPPING;
}

void m8010_diag_get(m8010_diag_state_t *out)
{
    *out = state;
    out->feedback_valid = bsp_m8010_get_feedback(&out->feedback) == PLATFORM_ERR_OK;
}

void m8010_diag_step(void)
{
    const uint32_t now = HAL_GetTick();
    if (state.phase == M8010_DIAG_OFF || now - last_poll_ms < R_POLL_MS) {
        return;
    }
    last_poll_ms = now;
    if (state.phase == M8010_DIAG_STOPPING) {
        const platform_err_t result = bsp_m8010_stop();
        if (result == PLATFORM_ERR_OK) {
            state.phase = stop_reason == PLATFORM_ERR_OK ? M8010_DIAG_READY : M8010_DIAG_FAULT;
            state.error = stop_reason;
        } else {
            state.error = result;
        }
        return;
    }

    const bool active = state.phase == M8010_DIAG_MOVING || state.phase == M8010_DIAG_HOLDING;
    const platform_err_t result = bsp_m8010_poll();
    if (result != PLATFORM_ERR_OK) {
        if (active) {
            request_stop(result);
        } else {
            state.phase = M8010_DIAG_FAULT;
            state.error = result;
        }
        return;
    }
    if (!active) {
        bsp_m8010_feedback_t feedback;
        if (bsp_m8010_get_feedback(&feedback) == PLATFORM_ERR_OK && feedback.mode != 0U) {
            request_stop(PLATFORM_ERR_FAIL);
        }
        return;
    }

    bsp_m8010_feedback_t feedback;
    if (bsp_m8010_get_feedback(&feedback) != PLATFORM_ERR_OK ||
        feedback.angle_deg < lower_deg - R_LIMIT_MARGIN_DEG ||
        feedback.angle_deg > upper_deg + R_LIMIT_MARGIN_DEG) {
        request_stop(PLATFORM_ERR_FAIL);
        return;
    }
    if (state.phase == M8010_DIAG_HOLDING) {
        if (feedback.mode != 1U) {
            request_stop(PLATFORM_ERR_FAIL);
        }
        return;
    }
    if (now - move_started_ms >= move_timeout_ms) {
        request_stop(PLATFORM_ERR_TIMEOUT);
        return;
    }
    if (feedback.final_target_sent && fabsf(feedback.angle_deg - state.target_deg) <= R_ANGLE_TOLERANCE_DEG &&
        fabsf(feedback.speed_deg_s) <= R_SPEED_TOLERANCE_DEG_S) {
        if (++settled_samples >= R_SETTLE_SAMPLES) {
            state.phase = M8010_DIAG_HOLDING;
        }
    } else {
        settled_samples = 0U;
    }
}
