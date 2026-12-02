#include "m8010_diag.h"

#include <math.h>
#include "board_m8010_config.h"
#include "usart.h"

#define R_POLL_MS 10U
#define R_SETTLE_WINDOW_MS 150U
#define R_SETTLE_MAX_SPEED_DEG_S 10.0f
#define R_MODE_MISMATCH_SAMPLES 3U

static m8010_diag_state_t state;
static uint32_t last_poll_ms;
static bool settling;
static uint32_t settle_start_ms;
static unsigned mode_mismatch_samples;

static void request_stop(platform_err_t reason, m8010_diag_issue_t issue)
{
    if (state.phase != M8010_DIAG_OFF) {
        state.phase = M8010_DIAG_STOPPING;
        state.error = reason;
        state.issue = issue;
        mode_mismatch_samples = 0U;
    }
}

static void update_stopped_state(platform_err_t result, const bsp_m8010_feedback_t *feedback)
{
    if (feedback != NULL && feedback->motor_error != 0U) {
        state.phase = M8010_DIAG_FAULT;
        state.error = PLATFORM_ERR_FAIL;
        state.issue = M8010_DIAG_ISSUE_DEVICE;
        return;
    }
    /* 电机报码后，只有健康的停止模式反馈才能恢复接收目标。 */
    if (state.phase == M8010_DIAG_FAULT && (feedback == NULL || feedback->mode != 0U)) {
        return;
    }
    state.phase = M8010_DIAG_READY;
    state.error = result;
    state.issue = result == PLATFORM_ERR_OK ? M8010_DIAG_ISSUE_NONE : M8010_DIAG_ISSUE_FEEDBACK;
    if (feedback != NULL && feedback->mode != 0U) {
        state.error = PLATFORM_ERR_BUSY;
        state.issue = M8010_DIAG_ISSUE_MODE;
    }
}

static bool speed_settled(const bsp_m8010_feedback_t *feedback, uint32_t now)
{
    if (!feedback->final_target_sent || fabsf(feedback->speed_deg_s) > R_SETTLE_MAX_SPEED_DEG_S) {
        settling = false;
        return false;
    }
    if (!settling) {
        settling = true;
        settle_start_ms = now;
    }
    return now - settle_start_ms >= R_SETTLE_WINDOW_MS;
}

platform_err_t m8010_diag_open(uint8_t id, int8_t direction)
{
    if (m8010_diag_busy() || state.phase == M8010_DIAG_HOLDING) {
        return PLATFORM_ERR_BUSY;
    }
    if (id > 14U || (direction != 1 && direction != -1)) {
        return PLATFORM_ERR_PARAM;
    }
    if (state.phase != M8010_DIAG_OFF) {
        const platform_err_t result = bsp_m8010_close();
        if (result != PLATFORM_ERR_OK) {
            request_stop(result, M8010_DIAG_ISSUE_FEEDBACK);
            return result;
        }
    }
    /* 此阶段仅发送停止并读取编码器。 */
    const bsp_m8010_config_t config = {
        .id = id, .direction = direction,
        .max_command_deg_s = BOARD_M8010_SPEED_DEG_S,
        .kp = BOARD_M8010_KP_X1000 / 1000.0f,
        .kd = BOARD_M8010_KD_X1000 / 1000.0f
    };
    const platform_err_t result = bsp_m8010_init(&huart5, &config);
    state = (m8010_diag_state_t){
        .phase = result == PLATFORM_ERR_OK ? M8010_DIAG_READY : M8010_DIAG_OFF,
        .error = result, .id = id, .direction = direction,
        .issue = result == PLATFORM_ERR_OK ? M8010_DIAG_ISSUE_NONE : M8010_DIAG_ISSUE_FEEDBACK
    };
    last_poll_ms = HAL_GetTick();
    mode_mismatch_samples = 0U;
    return result;
}

platform_err_t m8010_diag_move(float target)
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
    if (feedback.mode != (state.phase == M8010_DIAG_HOLDING ? 1U : 0U)) {
        return PLATFORM_ERR_BUSY;
    }
    const platform_err_t result = bsp_m8010_set_target_angle_deg(target);
    if (result == PLATFORM_ERR_OK) {
        state.target_deg = target;
        state.command_valid = false;
        state.phase = M8010_DIAG_MOVING;
        state.error = PLATFORM_ERR_OK;
        state.issue = M8010_DIAG_ISSUE_NONE;
        settling = false;
    }
    return result;
}

void m8010_diag_stop(void)
{
    if (state.phase != M8010_DIAG_READY && state.phase != M8010_DIAG_STOPPING) {
        request_stop(PLATFORM_ERR_OK, M8010_DIAG_ISSUE_NONE);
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
            bsp_m8010_feedback_t feedback;
            const bool has_feedback = bsp_m8010_get_feedback(&feedback) == PLATFORM_ERR_OK;
            update_stopped_state(result, has_feedback ? &feedback : NULL);
        } else {
            state.error = result;
            if (state.issue == M8010_DIAG_ISSUE_NONE) {
                state.issue = M8010_DIAG_ISSUE_FEEDBACK;
            }
        }
        return;
    }

    const bool active = state.phase == M8010_DIAG_MOVING || state.phase == M8010_DIAG_HOLDING;
    const platform_err_t result = bsp_m8010_poll();
    bsp_m8010_feedback_t feedback;
    const bool has_feedback = bsp_m8010_get_feedback(&feedback) == PLATFORM_ERR_OK;
    if (!active) {
        update_stopped_state(result, has_feedback ? &feedback : NULL);
        return;
    }

    if (result == PLATFORM_ERR_BUSY && !has_feedback) {
        state.error = result;
        state.issue = M8010_DIAG_ISSUE_FEEDBACK;
        settling = false;
        return;
    }
    if (result != PLATFORM_ERR_OK || !has_feedback) {
        request_stop(result != PLATFORM_ERR_OK ? result : PLATFORM_ERR_FAIL,
                     has_feedback && feedback.motor_error != 0U ?
                         M8010_DIAG_ISSUE_DEVICE : M8010_DIAG_ISSUE_FEEDBACK);
        return;
    }
    state.error = PLATFORM_ERR_OK;
    state.issue = M8010_DIAG_ISSUE_NONE;
    state.command_deg = feedback.command_deg;
    state.command_valid = true;
    if (feedback.mode != 1U) {
        settling = false;
        if (++mode_mismatch_samples >= R_MODE_MISMATCH_SAMPLES) {
            request_stop(PLATFORM_ERR_FAIL, M8010_DIAG_ISSUE_MODE);
        }
        return;
    }
    mode_mismatch_samples = 0U;
    if (state.phase == M8010_DIAG_HOLDING) {
        return;
    }
    if (speed_settled(&feedback, now)) {
        state.phase = M8010_DIAG_HOLDING;
    }
}
