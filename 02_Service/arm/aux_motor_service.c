/**
 * @file
 * @brief 执行机械臂 X/Z 轴的 CAN 命令并维护反馈状态
 */
#include "aux_motor_service.h"

#include "board_zdt_config.h"
#include "cmsis_os2.h"
#include <stddef.h>

#define AUX_CONFIRM_MS 1000U
#define AUX_FLAGS_PERIOD_MS 100U
#define AUX_POSITION_PERIOD_MS 100U
#define AUX_STOP_RETRY_MS 100U

typedef enum { COMMAND_EMPTY, COMMAND_QUEUED, COMMAND_SENDING } command_state_t;

typedef struct {
    uint32_t slot;
    aux_status_t status;
    aux_request_t request;
    command_state_t command; /* 当前命令的排队和发送状态 */
    bool monitoring;        /* 运动命令已发出 继续检查驱动和反馈 */
    bool refresh;           /* 调用方请求查询一次驱动状态 */
    bool observed_motion;   /* 本次位置命令之后已观察到移动 */
    uint32_t speed_ms;      /* 速度命令最近一次续期的时刻 */
    uint32_t confirm_ms;    /* 使能或失能命令发送的时刻 */
    uint32_t flags_base;    /* 命令发送前的驱动状态序号 */
    uint32_t flags_ms;      /* 最近一次请求驱动状态的时刻 */
    uint32_t retry_after;   /* 停止或失能命令的下次重试时刻 */
    int64_t position_base;  /* 位置命令发送前的反馈计数 */
} aux_axis_t;

static aux_axis_t axes[] = {
    {.slot = CFG_ZDT_X_SLOT, .status.address = CFG_ZDT_SLOT4_ADDR},
    {.slot = CFG_ZDT_Z_SLOT, .status.address = CFG_ZDT_SLOT5_ADDR}
};
#define AUX_AXIS_COUNT (sizeof(axes) / sizeof(axes[0]))
static osMutexId_t mutex;
static uint32_t poll_ms;
static unsigned poll_index;

static bool lock(void)
{
    return mutex != NULL && osMutexAcquire(mutex, osWaitForever) == osOK;
}

static void unlock(void)
{
    (void)osMutexRelease(mutex);
}

static aux_axis_t *find_axis(uint8_t address)
{
    for (unsigned i = 0; i < AUX_AXIS_COUNT; ++i) {
        if (axes[i].status.address == address) return &axes[i];
    }
    return NULL;
}

static bool position_fresh(const bsp_zdt_state_t *feedback, uint32_t now)
{
    return feedback->position_valid && now - feedback->position_ms < AUX_FEEDBACK_MS;
}

static bool driver_fault(const bsp_zdt_state_t *feedback)
{
    return feedback->faults || (feedback->flags & (ZDT_FLAG_STALL | ZDT_FLAG_PROTECT));
}

static bool driver_ready(const bsp_zdt_state_t *feedback, uint32_t now)
{
    return position_fresh(feedback, now) && (feedback->flags & ZDT_FLAG_ENABLE) && !driver_fault(feedback);
}

static bool motion_command(aux_op_t op)
{
    return op == AUX_SPEED || op == AUX_POSITION;
}

static bool axis_moving(const aux_axis_t *axis)
{
    return axis->status.phase == AUX_SPEED_SENT || axis->status.phase == AUX_POSITION_SENT ||
           (axis->command != COMMAND_EMPTY && motion_command(axis->status.op));
}

static bool command_in_progress(const aux_axis_t *axis)
{
    return axis->command != COMMAND_EMPTY || axis->status.phase == AUX_CONFIRM;
}

static void set_pending(aux_axis_t *axis, aux_request_t request)
{
    axis->request = request;
    axis->command = COMMAND_QUEUED;
    axis->retry_after = 0U;
    axis->status.op = request.op;
}

static void queue_command(aux_axis_t *axis, aux_request_t request, platform_err_t error)
{
    set_pending(axis, request);
    ++axis->status.sequence;
    axis->status.phase = AUX_QUEUED;
    axis->status.error = error;
}

/** @brief 停止可覆盖待执行命令 已在处理的失能优先 */
static void queue_stop(aux_axis_t *axis, platform_err_t error)
{
    if (axis->status.op == AUX_DISABLE && command_in_progress(axis)) return;
    queue_command(axis, (aux_request_t){.op = AUX_STOP}, error);
}

static bool valid_request(const aux_request_t *request)
{
    switch (request->op) {
    case AUX_ENABLE:
    case AUX_DISABLE:
    case AUX_STOP:
        return true;
    case AUX_SPEED:
        return request->value >= -(int32_t)ZDT_RPM_X10_MAX &&
               request->value <= (int32_t)ZDT_RPM_X10_MAX;
    case AUX_POSITION:
        return request->mode <= ZDT_POS_REL_NOW &&
               request->value >= -AUX_PULSE_LIMIT && request->value <= AUX_PULSE_LIMIT &&
               request->speed > 0U && request->speed <= ZDT_RPM_X10_MAX;
    default:
        return false;
    }
}

platform_err_t aux_motor_init(void)
{
    if (mutex != NULL) return PLATFORM_ERR_ALREADY_INIT;
    const osMutexAttr_t attr = {.name = "aux_motor", .attr_bits = osMutexPrioInherit};
    mutex = osMutexNew(&attr);
    if (mutex == NULL) return PLATFORM_ERR_NO_MEMORY;
    for (unsigned i = 0; i < AUX_AXIS_COUNT; ++i) {
        queue_stop(&axes[i], PLATFORM_ERR_OK);
    }
    return PLATFORM_ERR_OK;
}

platform_err_t aux_motor_get(uint8_t address, aux_status_t *out)
{
    const aux_axis_t *axis = find_axis(address);
    if (axis == NULL || out == NULL) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    *out = axis->status;
    unlock();
    return PLATFORM_ERR_OK;
}

platform_err_t aux_motor_submit(uint8_t address, aux_request_t request, uint32_t now, uint32_t *sequence)
{
    aux_axis_t *axis = find_axis(address);
    if (axis == NULL || sequence == NULL || !valid_request(&request)) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;

    platform_err_t result = PLATFORM_ERR_OK;
    if (request.op == AUX_STOP) {
        queue_stop(axis, PLATFORM_ERR_OK);
    } else if (request.op == AUX_DISABLE) {
        queue_command(axis, request, PLATFORM_ERR_OK);
    } else if (command_in_progress(axis) || (request.op == AUX_ENABLE && axis->monitoring)) {
        result = PLATFORM_ERR_BUSY;
    } else if (request.op == AUX_SPEED && axis->status.phase == AUX_SPEED_SENT &&
               request.value == axis->request.value && request.accel == axis->request.accel) {
        axis->speed_ms = now;
    } else if (motion_command(request.op) &&
               (!axis->status.enable_confirmed || !driver_ready(&axis->status.feedback, now) || axis_moving(axis))) {
        result = PLATFORM_ERR_BUSY;
    } else {
        queue_command(axis, request, PLATFORM_ERR_OK);
        if (request.op == AUX_SPEED) axis->speed_ms = now;
    }
    *sequence = axis->status.sequence;
    unlock();
    return result;
}

void aux_motor_stop_all(void)
{
    if (!lock()) return;
    for (unsigned i = 0; i < AUX_AXIS_COUNT; ++i) {
        queue_stop(&axes[i], PLATFORM_ERR_OK);
    }
    unlock();
}

bool aux_motor_is_moving(void)
{
    if (!lock()) return false;
    const bool active = axis_moving(&axes[0]) || axis_moving(&axes[1]);
    unlock();
    return active;
}

platform_err_t aux_motor_refresh(uint8_t address)
{
    aux_axis_t *axis = find_axis(address);
    if (axis == NULL) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    axis->refresh = true;
    unlock();
    return PLATFORM_ERR_OK;
}

/** @brief 使用命令之后的新回包确认使能状态或位置到位 */
static void update_phase(aux_axis_t *axis, const bsp_zdt_state_t *feedback, uint32_t now)
{
    const bool new_flags = feedback->flags_sequence != axis->flags_base;
    if (axis->status.phase == AUX_CONFIRM) {
        const bool enabled = axis->status.op == AUX_ENABLE;
        if (new_flags && feedback->flags_valid && now - feedback->flags_ms < AUX_FEEDBACK_MS &&
            ((feedback->flags & ZDT_FLAG_ENABLE) != 0U) == enabled) {
            const bool fault = enabled && driver_fault(feedback);
            axis->status.enable_confirmed = enabled && !fault;
            axis->status.phase = fault ? AUX_ERROR : AUX_IDLE;
            axis->status.error = fault ? PLATFORM_ERR_FAIL : PLATFORM_ERR_OK;
        } else if (now - axis->confirm_ms >= AUX_CONFIRM_MS) {
            axis->status.phase = AUX_ERROR;
            axis->status.error = PLATFORM_ERR_TIMEOUT;
        }
    } else if (axis->status.phase == AUX_POSITION_SENT) {
        const bool reached = (feedback->flags & ZDT_FLAG_REACHED) != 0U;
        axis->observed_motion |= feedback->position_raw != axis->position_base ||
                                 (new_flags && feedback->flags_valid && !reached);
        if (axis->observed_motion && new_flags && reached && position_fresh(feedback, now)) {
            axis->status.phase = AUX_POSITION_DONE;
        }
    }
}

/** @brief 根据 CAN 发送结果更新当前命令 失败时保留停止或失能的重试 */
static void finish_command(aux_axis_t *axis, platform_err_t result, uint32_t now)
{
    const aux_op_t op = axis->request.op;
    if (result != PLATFORM_ERR_OK) {
        axis->status.phase = AUX_ERROR;
        axis->status.error = result;
        if (op == AUX_STOP || op == AUX_DISABLE) {
            axis->command = COMMAND_QUEUED;
            axis->retry_after = now + AUX_STOP_RETRY_MS;
        } else if (motion_command(op)) {
            /* 为同一个失败命令排入停止 保留上层正在跟踪的序号。 */
            set_pending(axis, (aux_request_t){.op = AUX_STOP});
            axis->monitoring = true;
        }
        return;
    }

    switch (op) {
    case AUX_ENABLE:
    case AUX_DISABLE:
        if (op == AUX_DISABLE) {
            axis->monitoring = false;
            axis->status.error = PLATFORM_ERR_OK;
        }
        axis->status.phase = AUX_CONFIRM;
        axis->confirm_ms = now;
        axis->flags_ms = now - AUX_FLAGS_PERIOD_MS;
        break;
    case AUX_STOP:
        axis->monitoring = false;
        axis->status.phase = axis->status.error == PLATFORM_ERR_OK ? AUX_STOP_SENT : AUX_ERROR;
        break;
    case AUX_SPEED:
    case AUX_POSITION:
        axis->monitoring = true;
        axis->status.phase = op == AUX_SPEED ? AUX_SPEED_SENT : AUX_POSITION_SENT;
        break;
    }
}

static platform_err_t send_command(uint32_t slot, const aux_request_t *request)
{
    switch (request->op) {
    case AUX_ENABLE: return bsp_zdt_enable(slot);
    case AUX_DISABLE: return bsp_zdt_disable(slot);
    case AUX_STOP: return bsp_zdt_stop(slot);
    case AUX_SPEED: return bsp_zdt_set_speed_x10(slot, (int16_t)request->value, request->accel);
    case AUX_POSITION:
        return bsp_zdt_run_position(slot, (zdt_pos_mode_t)request->mode, request->value,
                                    request->speed, request->accel);
    default: return PLATFORM_ERR_PARAM;
    }
}

static void process_axis(aux_axis_t *axis, uint32_t now)
{
    bsp_zdt_state_t feedback = {0};
    const platform_err_t read = bsp_zdt_get_state(axis->slot, &feedback);
    if (read == PLATFORM_ERR_NOT_INITIALIZED || !lock()) return;
    if (read == PLATFORM_ERR_OK) {
        axis->status.feedback = feedback;
        if (feedback.flags_valid && (!(feedback.flags & ZDT_FLAG_ENABLE) || feedback.faults)) {
            axis->status.enable_confirmed = false;
        }
    }

    const bool lease_expired = axis->request.op == AUX_SPEED && now - axis->speed_ms >= AUX_SPEED_LEASE_MS;
    const bool ready = read == PLATFORM_ERR_OK && driver_ready(&feedback, now);
    if (axis->monitoring && !command_in_progress(axis) &&
        (lease_expired || !axis->status.enable_confirmed || !ready)) {
        queue_stop(axis, lease_expired || !position_fresh(&feedback, now) ? PLATFORM_ERR_TIMEOUT : PLATFORM_ERR_FAIL);
    }
    update_phase(axis, &feedback, now);

    const bool refresh = axis->refresh || (axis->status.phase == AUX_CONFIRM &&
                                          now - axis->flags_ms >= AUX_FLAGS_PERIOD_MS);
    axis->refresh = false;
    if (refresh) axis->flags_ms = now;

    const bool send = axis->command == COMMAND_QUEUED &&
                      (axis->retry_after == 0U || (int32_t)(now - axis->retry_after) >= 0);
    const aux_request_t request = axis->request;
    const uint32_t sequence = axis->status.sequence;
    if (send) {
        axis->command = COMMAND_SENDING;
        axis->flags_base = feedback.flags_sequence;
        axis->position_base = feedback.position_raw;
        axis->observed_motion = false;
    }
    unlock();

    /* 释放互斥后才访问 CAN 其他任务仍可排队请求。 */
    if (refresh) (void)bsp_zdt_request_flags(axis->slot);
    if (!send) return;
    const platform_err_t result = motion_command(request.op) && (!ready || lease_expired)
        ? PLATFORM_ERR_BUSY : send_command(axis->slot, &request);

    if (!lock()) return;
    /* 停止或失能可以覆盖当前命令 回写时按序号确认归属。 */
    if (axis->status.sequence == sequence) {
        axis->command = COMMAND_EMPTY;
        finish_command(axis, result, now);
    }
    unlock();
}

void aux_motor_process(uint32_t now)
{
    for (unsigned i = 0; i < AUX_AXIS_COUNT; ++i) {
        process_axis(&axes[i], now);
    }
    /* 两轴交替查询位置 状态查询由确认流程或调用方发起。 */
    if (now - poll_ms >= AUX_POSITION_PERIOD_MS) {
        (void)bsp_zdt_request_position(axes[poll_index].slot);
        poll_ms = now;
        poll_index = (poll_index + 1U) % AUX_AXIS_COUNT;
    }
}
