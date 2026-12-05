/**
 * @file
 * @brief 按反馈推进机械臂动作，CAN 和 UART5 由原任务访问
 */
#include "arm_service.h"

#include "aux_motor_service.h"
#include "board_arm_config.h"
#include "board_zdt_config.h"
#include "bsp_sts3032.h"
#include "chassis_service.h"
#include "cmsis_os2.h"
#include "m8010_diag.h"
#include "sts3032_protocol.h"
#include <math.h>

#define ARM_FLAGS_PERIOD_MS 100U
#define ARM_GRIP_POLL_MS 50U
#define ARM_RETRY_MS 100U

typedef enum {
    STEP_START,  /* 等待执行器可接受目标 */
    STEP_ENABLE, /* 等待 X/Z 使能应答 */
    STEP_MOVING  /* 等待已下发的目标到位 */
} step_phase_t;

/** @brief 本步单个 CAN 轴的执行进度及反馈请求时间 */
typedef struct {
    step_phase_t phase;
    uint32_t sequence;
    uint32_t flags_ms;
} xz_step_t;

static osMutexId_t arm_mutex;
static arm_status_t arm;
static const arm_step_t *steps;
static const arm_step_t pick_steps[] = ARM_PICK_STEPS;
static const arm_step_t place_steps[] = ARM_PLACE_STEPS;
static const arm_step_t retract_steps[] = ARM_RETRACT_STEPS;
static xz_step_t xz_steps[2];
static uint32_t step_ms, grip_ms, r_retry_ms;
static bool r_step_commanded, r_commanded, r_stop_pending, grip_commanded, grip_stop_needed;
static m8010_diag_state_t r_status;
static int64_t home_raw[2];
static bool home_set[2];
static const uint8_t addresses[2] = {CFG_ZDT_SLOT4_ADDR, CFG_ZDT_SLOT5_ADDR};
static const uint8_t xz_masks[2] = {ARM_AXIS_X, ARM_AXIS_Z};
static const uint32_t pulses_per_rev[2] = {ARM_X_PULSES_PER_REV, ARM_Z_PULSES_PER_REV};

static bool lock_arm(void)
{
    return arm_mutex != NULL && osMutexAcquire(arm_mutex, osWaitForever) == osOK;
}

static void unlock_arm(void)
{
    (void)osMutexRelease(arm_mutex);
}

static bool busy(void)
{
    return arm.phase == ARM_RUNNING || arm.phase == ARM_STOPPING;
}

static int64_t abs_raw(int64_t value)
{
    return value < 0 ? -value : value;
}

static bool valid_position(const bsp_zdt_state_t *feedback, uint32_t now)
{
    return feedback->position_valid && !feedback->faults && now - feedback->position_ms < AUX_FEEDBACK_MS;
}

static bool axis_stopped(const aux_status_t *axis)
{
    return axis->phase == AUX_IDLE || axis->phase == AUX_STOP_SENT;
}

static bool r_stopped(void)
{
    return r_status.feedback_valid && r_status.feedback.mode == 0U &&
           (r_status.phase == M8010_DIAG_READY || r_status.phase == M8010_DIAG_FAULT);
}

/**
 * @brief 建立上电坐标并更新各轴的位置快照
 * @param axes 按 X、Z 顺序排列的 CAN 状态
 * @param now 当前毫秒计数 用于检查反馈时效
 */
static void refresh_positions(const aux_status_t axes[2], uint32_t now)
{
    const bool x_valid = valid_position(&axes[0].feedback, now);
    const bool z_valid = valid_position(&axes[1].feedback, now);
    const bool r_valid = r_status.feedback_valid && r_status.feedback.motor_error == 0U;
    const bool valid[] = {x_valid, z_valid};
    for (unsigned i = 0; i < 2U; ++i) {
        if (!home_set[i] && valid[i] && axis_stopped(&axes[i])) {
            home_raw[i] = axes[i].feedback.position_raw;
            home_set[i] = true;
        }
    }
    /* R 轴初始化已在第一帧有效停止回包时建立零点。 */
    if (arm.phase == ARM_REFERENCING && home_set[0] && home_set[1] && r_valid && r_stopped()) {
        arm.reference_valid = true;
        arm.phase = ARM_READY;
    }
    arm.x_valid = home_set[0] && x_valid;
    arm.z_valid = home_set[1] && z_valid;
    arm.r_valid = r_valid;
    if (arm.x_valid) arm.x_raw = axes[0].feedback.position_raw - home_raw[0];
    if (arm.z_valid) arm.z_raw = axes[1].feedback.position_raw - home_raw[1];
    if (arm.r_valid) arm.r_deg = r_status.feedback.angle_deg;
}

/** @brief 结束动作组并通知 CAN 和 UART5 执行方停止 */
static void request_stop(platform_err_t error, uint32_t now)
{
    arm.phase = ARM_STOPPING;
    arm.error = error;
    arm.stop_error = PLATFORM_ERR_OK;
    r_stop_pending = r_commanded || r_status.phase == M8010_DIAG_MOVING ||
                     r_status.phase == M8010_DIAG_HOLDING || r_status.phase == M8010_DIAG_STOPPING;
    aux_motor_stop_all();
    grip_ms = now - ARM_RETRY_MS;
}

static platform_err_t validate_move(const arm_step_t *step)
{
    const uint8_t axes = step->target.move.axes;
    if (axes == 0U || (axes & ~(ARM_AXIS_X | ARM_AXIS_Z | ARM_AXIS_R)) != 0U) {
        return PLATFORM_ERR_PARAM;
    }
    if ((axes & (ARM_AXIS_X | ARM_AXIS_Z)) != 0U && step->speed_x10 > ZDT_RPM_X10_MAX) {
        return PLATFORM_ERR_PARAM;
    }
    const int32_t targets[2] = {step->target.move.x_pulse, step->target.move.z_pulse};
    for (unsigned i = 0; i < 2U; ++i) {
        if ((axes & xz_masks[i]) == 0U) continue;
        if (pulses_per_rev[i] == 0U) return PLATFORM_ERR_NOT_INITIALIZED;
        if (pulses_per_rev[i] > 1000000U || abs_raw(targets[i]) > AUX_PULSE_LIMIT) {
            return PLATFORM_ERR_PARAM;
        }
    }
    if ((axes & ARM_AXIS_R) != 0U && !isfinite(step->target.move.r_deg)) return PLATFORM_ERR_PARAM;
    return PLATFORM_ERR_OK;
}

static platform_err_t validate(const arm_step_t *step)
{
    if (step->kind == ARM_STEP_NONE) return PLATFORM_ERR_NOT_INITIALIZED;
    if (step->kind == ARM_STEP_WAIT) return PLATFORM_ERR_OK;
    if (step->timeout_ms == 0U || step->timeout_ms > INT32_MAX) return PLATFORM_ERR_PARAM;
    switch (step->kind) {
    case ARM_STEP_MOVE:
        return validate_move(step);
    case ARM_STEP_GRIP_OPEN:
    case ARM_STEP_GRIP_CLOSE:
        return ARM_GRIP_SPEED > 0U && ARM_GRIP_SPEED <= INT16_MAX &&
               ARM_GRIP_OPEN_POSITION <= STS3032_POSITION_MAX && ARM_GRIP_CLOSE_POSITION <= STS3032_POSITION_MAX &&
               ARM_GRIP_OPEN_POSITION != ARM_GRIP_CLOSE_POSITION ? PLATFORM_ERR_OK : PLATFORM_ERR_NOT_INITIALIZED;
    default:
        return PLATFORM_ERR_PARAM;
    }
}

static void begin_step(uint32_t now)
{
    step_ms = now;
    grip_ms = now - ARM_GRIP_POLL_MS;
    grip_commanded = false;
    r_step_commanded = false;
    for (unsigned i = 0U; i < 2U; ++i) {
        xz_steps[i] = (xz_step_t){.phase = STEP_START, .flags_ms = now - ARM_FLAGS_PERIOD_MS};
    }
    arm.step_kind = steps[arm.step_index].kind;
}

static bool step_expired(const arm_step_t *step, uint32_t now)
{
    return now - step_ms >= step->timeout_ms;
}

platform_err_t arm_service_init(void)
{
    if (arm_mutex != NULL) return PLATFORM_ERR_ALREADY_INIT;
    const osMutexAttr_t attr = {.name = "arm", .attr_bits = osMutexPrioInherit};
    arm_mutex = osMutexNew(&attr);
    return arm_mutex != NULL ? PLATFORM_ERR_OK : PLATFORM_ERR_NO_MEMORY;
}

platform_err_t arm_service_start_group(const arm_step_t *group, uint16_t count)
{
    if (group == NULL || count == 0U) return PLATFORM_ERR_PARAM;
    for (uint16_t i = 0; i < count; ++i) {
        const platform_err_t result = validate(&group[i]);
        if (result != PLATFORM_ERR_OK) return result;
    }
    if (!lock_arm()) return PLATFORM_ERR_NOT_INITIALIZED;
    platform_err_t result = PLATFORM_ERR_OK;
    chassis_status_t chassis;
    if (busy()) {
        result = PLATFORM_ERR_BUSY;
    } else if (!arm.reference_valid) {
        result = PLATFORM_ERR_NOT_INITIALIZED;
    } else if (aux_motor_is_moving() ||
               r_status.phase == M8010_DIAG_MOVING || r_status.phase == M8010_DIAG_STOPPING ||
               chassis_get_status(&chassis) != PLATFORM_ERR_OK || chassis.phase != CHASSIS_MOTION_IDLE ||
               chassis.shutdown_pending) {
        result = PLATFORM_ERR_BUSY;
    } else {
        steps = group;
        arm.step_index = 0U;
        arm.step_count = count;
        arm.phase = ARM_RUNNING;
        arm.error = PLATFORM_ERR_OK;
        arm.stop_error = PLATFORM_ERR_OK;
        r_commanded = false;
        begin_step(HAL_GetTick());
    }
    unlock_arm();
    return result;
}

platform_err_t arm_service_start(arm_action_t action)
{
    switch (action) {
    case ARM_ACTION_PICK: return arm_service_start_group(pick_steps, sizeof(pick_steps) / sizeof(pick_steps[0]));
    case ARM_ACTION_PLACE: return arm_service_start_group(place_steps, sizeof(place_steps) / sizeof(place_steps[0]));
    case ARM_ACTION_RETRACT:
        return arm_service_start_group(retract_steps, sizeof(retract_steps) / sizeof(retract_steps[0]));
    default: return PLATFORM_ERR_PARAM;
    }
}

bool arm_service_stop(void)
{
    if (!lock_arm()) return false;
    if (arm.phase == ARM_RUNNING || arm.phase == ARM_DONE) {
        request_stop(PLATFORM_ERR_OK, HAL_GetTick());
    }
    const bool stopping = arm.phase == ARM_STOPPING;
    unlock_arm();
    return stopping;
}

platform_err_t arm_service_get_state(arm_status_t *out)
{
    if (out == NULL) return PLATFORM_ERR_PARAM;
    if (!lock_arm()) return PLATFORM_ERR_NOT_INITIALIZED;
    *out = arm;
    unlock_arm();
    return PLATFORM_ERR_OK;
}

bool arm_service_is_busy(void)
{
    if (!lock_arm()) return false;
    const bool active = busy();
    unlock_arm();
    return active;
}

bool arm_service_manual_begin(void)
{
    /* 独立协议测试入口可在没有机械臂任务的情况下使用。 */
    if (arm_mutex == NULL) return true;
    if (!lock_arm()) return false;
    if (!busy()) return true;
    unlock_arm();
    return false;
}

void arm_service_manual_end(bool r_reference_changed)
{
    if (arm_mutex == NULL) return;
    /* 诊断命令也由 UART5 所属任务执行 及时同步 R 轴状态。 */
    m8010_diag_get(&r_status);
    if (r_reference_changed) {
        /* 只更新 R 轴参考 保留 X/Z 的上电零点。 */
        arm.reference_valid = false;
        arm.r_valid = false;
        arm.phase = ARM_REFERENCING;
    }
    unlock_arm();
}

void arm_service_process_r(void)
{
    if (!lock_arm()) {
        m8010_diag_step();
        return;
    }
    const uint32_t now = HAL_GetTick();
    if (r_stop_pending) m8010_diag_stop();
    if (arm.phase == ARM_REFERENCING && r_status.phase == M8010_DIAG_OFF &&
        (int32_t)(now - r_retry_ms) >= 0) {
        (void)m8010_diag_open(ARM_R_ID, ARM_R_DIRECTION);
        r_retry_ms = now + ARM_RETRY_MS;
    }
    /* UART5 任务直接从当前步骤读取目标 动作组只等待保持状态。 */
    if (arm.phase == ARM_RUNNING && arm.step_kind == ARM_STEP_MOVE && !r_step_commanded) {
        const arm_step_t *step = &steps[arm.step_index];
        if ((step->target.move.axes & ARM_AXIS_R) != 0U && !step_expired(step, now)) {
            const platform_err_t result = m8010_diag_move(step->target.move.r_deg);
            if (result == PLATFORM_ERR_OK) {
                r_commanded = true;
                r_step_commanded = true;
            } else if (result != PLATFORM_ERR_BUSY) {
                request_stop(result, now);
            }
        }
    }
    m8010_diag_step();
    m8010_diag_get(&r_status);
    if (r_stop_pending && r_stopped()) r_stop_pending = false;
    if (arm.phase == ARM_RUNNING && r_commanded &&
        (r_status.phase == M8010_DIAG_STOPPING || r_status.phase == M8010_DIAG_FAULT ||
         r_status.phase == M8010_DIAG_READY || r_status.phase == M8010_DIAG_OFF)) {
        request_stop(r_status.error != PLATFORM_ERR_OK ? r_status.error : PLATFORM_ERR_FAIL, now);
    }
    unlock_arm();
}

/** @brief 按相对零点的脉冲目标移动 X/Z 并用编码器反馈确认到位 */
static platform_err_t process_xz(const arm_step_t *step, unsigned index,
                                 const aux_status_t *axis, uint32_t now)
{
    xz_step_t *progress = &xz_steps[index];
    const uint32_t ppr = pulses_per_rev[index];
    const int64_t tolerance = index == 0U ? ARM_X_TOL_RAW : ARM_Z_TOL_RAW;
    const int32_t target = index == 0U ? step->target.move.x_pulse : step->target.move.z_pulse;
    const int64_t current_raw = axis->feedback.position_raw - home_raw[index];
    /* 将目标脉冲和当前位置的计数同尺度相减 下发前再四舍五入到整脉冲。 */
    const int64_t delta_scaled = target * ARM_XZ_RAW_PER_REV - current_raw * ppr;
    const int64_t magnitude = abs_raw(delta_scaled);
    const bool at_target = magnitude <= tolerance * ppr;
    if (progress->phase != STEP_START &&
        (axis->sequence != progress->sequence || axis->phase == AUX_ERROR || axis->op == AUX_STOP)) {
        return axis->error != PLATFORM_ERR_OK ? axis->error : PLATFORM_ERR_FAIL;
    }
    if (progress->phase == STEP_ENABLE) {
        if (axis->enable_confirmed && axis->phase == AUX_IDLE) progress->phase = STEP_START;
        return PLATFORM_ERR_BUSY;
    }
    if (now - progress->flags_ms >= ARM_FLAGS_PERIOD_MS) {
        progress->flags_ms = now;
        (void)aux_motor_refresh(addresses[index]);
    }
    if (progress->phase == STEP_MOVING) {
        /* 驱动到位后再确认当前位置落在动作表的目标范围内。 */
        return axis->phase == AUX_POSITION_DONE && valid_position(&axis->feedback, now) &&
               at_target ? PLATFORM_ERR_OK : PLATFORM_ERR_BUSY;
    }
    if (!valid_position(&axis->feedback, now)) return PLATFORM_ERR_BUSY;
    if (at_target) return PLATFORM_ERR_OK;
    if (!axis->enable_confirmed) {
        const aux_request_t enable = {.op = AUX_ENABLE};
        const platform_err_t result = aux_motor_submit(addresses[index], enable, now, &progress->sequence);
        if (result == PLATFORM_ERR_OK) progress->phase = STEP_ENABLE;
        return result == PLATFORM_ERR_OK ? PLATFORM_ERR_BUSY : result;
    }
    const int64_t pulses = (magnitude + ARM_XZ_RAW_PER_REV / 2) / ARM_XZ_RAW_PER_REV;
    if (pulses == 0 || pulses > AUX_PULSE_LIMIT) return PLATFORM_ERR_PARAM;
    const aux_request_t command = {
        .op = AUX_POSITION, .mode = ZDT_POS_REL_NOW, .value = (int32_t)(delta_scaled < 0 ? -pulses : pulses),
        .speed = step->speed_x10 != 0U ? step->speed_x10 : ARM_XZ_DEFAULT_SPEED_X10,
        .accel = step->accel != 0U ? step->accel : ARM_XZ_DEFAULT_ACCEL
    };
    const platform_err_t result = aux_motor_submit(addresses[index], command, now, &progress->sequence);
    if (result == PLATFORM_ERR_OK) progress->phase = STEP_MOVING;
    return result == PLATFORM_ERR_OK ? PLATFORM_ERR_BUSY : result;
}

/** @brief 推进本步所选轴 所有轴都到位后结束本步 */
static platform_err_t process_move(const arm_step_t *step, const aux_status_t axes[2], uint32_t now)
{
    const uint8_t selected = step->target.move.axes;
    bool waiting = false;
    for (unsigned i = 0U; i < 2U; ++i) {
        if ((selected & xz_masks[i]) == 0U) continue;
        const platform_err_t result = process_xz(step, i, &axes[i], now);
        if (result == PLATFORM_ERR_BUSY) waiting = true;
        else if (result != PLATFORM_ERR_OK) return result;
    }
    /* R 轴沿用单轴调试的保持状态 确认属于本步下发的目标。 */
    if ((selected & ARM_AXIS_R) != 0U && (!r_step_commanded || r_status.phase != M8010_DIAG_HOLDING)) {
        waiting = true;
    }
    return waiting ? PLATFORM_ERR_BUSY : PLATFORM_ERR_OK;
}

/** @brief 夹爪串口同步事务由机械臂任务等候，等候期间释放服务互斥 */
static platform_err_t process_grip(const arm_step_t *step, uint32_t now)
{
    const uint16_t target = step->kind == ARM_STEP_GRIP_OPEN ? ARM_GRIP_OPEN_POSITION : ARM_GRIP_CLOSE_POSITION;
    if (grip_commanded && now - grip_ms < ARM_GRIP_POLL_MS) return PLATFORM_ERR_BUSY;

    bsp_sts3032_state_t sample;
    unlock_arm();
    platform_err_t result = bsp_sts3032_read_state(ARM_GRIP_ID, &sample);
    (void)lock_arm();
    arm.grip_valid = result == PLATFORM_ERR_OK;
    if (result != PLATFORM_ERR_OK) return result == PLATFORM_ERR_BUSY ? PLATFORM_ERR_FAIL : result;
    arm.grip_position = sample.position;
    if (sample.error != 0U) return PLATFORM_ERR_FAIL;
    if (arm.phase != ARM_RUNNING) return PLATFORM_ERR_BUSY;
    grip_ms = HAL_GetTick();
    if (step_expired(step, grip_ms)) return PLATFORM_ERR_TIMEOUT;
    if (sample.torque != 0U && sample.moving == 0U &&
        abs_raw((int64_t)sample.position - target) <= ARM_GRIP_TOL_POSITION) {
        return PLATFORM_ERR_OK;
    }
    if (grip_commanded) return sample.torque != 0U ? PLATFORM_ERR_BUSY : PLATFORM_ERR_FAIL;

    grip_stop_needed = true;
    if (sample.torque == 0U) {
        unlock_arm();
        result = bsp_sts3032_set_torque(ARM_GRIP_ID, 1U);
        (void)lock_arm();
        if (result != PLATFORM_ERR_OK) return result == PLATFORM_ERR_BUSY ? PLATFORM_ERR_FAIL : result;
        if (arm.phase != ARM_RUNNING) return PLATFORM_ERR_BUSY;
        if (step_expired(step, HAL_GetTick())) return PLATFORM_ERR_TIMEOUT;
    }
    unlock_arm();
    result = bsp_sts3032_move(ARM_GRIP_ID, target, 0U, ARM_GRIP_SPEED);
    (void)lock_arm();
    if (result != PLATFORM_ERR_OK) return result == PLATFORM_ERR_BUSY ? PLATFORM_ERR_FAIL : result;
    grip_commanded = true;
    return PLATFORM_ERR_BUSY;
}

static void finish_stop(const aux_status_t axes[2], uint32_t now)
{
    if (grip_stop_needed && now - grip_ms >= ARM_RETRY_MS) {
        grip_ms = now;
        unlock_arm();
        const platform_err_t result = bsp_sts3032_stop(ARM_GRIP_ID);
        (void)lock_arm();
        arm.stop_error = result;
        grip_stop_needed = result != PLATFORM_ERR_OK;
    }
    if (axes[0].phase == AUX_ERROR) arm.stop_error = axes[0].error;
    if (axes[1].phase == AUX_ERROR) arm.stop_error = axes[1].error;
    if (r_stop_pending && r_status.error != PLATFORM_ERR_OK) arm.stop_error = r_status.error;
    if (!grip_stop_needed && !r_stop_pending && axis_stopped(&axes[0]) && axis_stopped(&axes[1])) {
        arm.stop_error = PLATFORM_ERR_OK;
        arm.phase = arm.error == PLATFORM_ERR_OK ? ARM_STOPPED : ARM_FAULT;
    }
}

void arm_service_process(void)
{
    if (!lock_arm()) return;
    aux_status_t axes[2];
    if (aux_motor_get(addresses[0], &axes[0]) != PLATFORM_ERR_OK ||
        aux_motor_get(addresses[1], &axes[1]) != PLATFORM_ERR_OK) {
        unlock_arm();
        return;
    }
    const uint32_t now = HAL_GetTick();
    refresh_positions(axes, now);
    if (arm.phase == ARM_STOPPING) {
        finish_stop(axes, now);
    } else if (arm.phase == ARM_RUNNING) {
        const arm_step_t *step = &steps[arm.step_index];
        platform_err_t result;
        if (step->kind == ARM_STEP_WAIT) {
            result = now - step_ms >= step->target.wait_ms ? PLATFORM_ERR_OK : PLATFORM_ERR_BUSY;
        } else if (step_expired(step, now)) {
            result = PLATFORM_ERR_TIMEOUT;
        } else if (step->kind == ARM_STEP_MOVE) {
            result = process_move(step, axes, now);
        } else {
            result = process_grip(step, now);
        }
        if (arm.phase == ARM_RUNNING) {
            if (result == PLATFORM_ERR_OK) {
                if (++arm.step_index == arm.step_count) arm.phase = ARM_DONE;
                else begin_step(HAL_GetTick());
            } else if (result != PLATFORM_ERR_BUSY) {
                request_stop(result, HAL_GetTick());
            }
        }
    }
    unlock_arm();
}
