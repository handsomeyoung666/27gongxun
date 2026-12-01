/**
 * @file
 * @brief 单任务底盘反馈 运动调度和故障停车
 */
#include "chassis_service.h"

#include <float.h>
#include <math.h>
#include "board_chassis_config.h"
#include "can_port.h"
#include "cmsis_os2.h"
#include "mecanum.h"
#include "wt_imu_adaption.h"
#include "zdt_motor_adaption.h"

#define ALL_WHEELS ((1U << MECANUM_WHEEL_COUNT) - 1U) /* 四个底盘轮位的掩码 */
_Static_assert(CHASSIS_ODOM_MIN_WINDOW_MS > 0U && CHASSIS_ODOM_MIN_WINDOW_MS < CHASSIS_WHEEL_TIMEOUT_MS,
               "Odometry window must be positive and shorter than feedback timeout");

typedef enum {
    NONE, ARM, STOP, DISARM, SET_POSE, VELOCITY, LINE, TURN, LINE_THEN_TURN
} request_kind_t;

/** @brief 底盘任务信箱中的单条请求 */
typedef struct {
    request_kind_t kind;          /* 请求类型 */
    chassis_pose_t pose;          /* 目标位姿或里程计重置位姿 */
    chassis_velocity_t velocity;  /* 手动模式下的车体系速度 */
    chassis_turn_t dir;           /* 相对转弯方向 组合动作中零表示使用世界系目标航向 */
    float travel_yaw_deg;         /* 导航要求平移时保持的世界系航向 */
    bool navigation;              /* 导航路段使用规划航向和单组停稳确认 */
} request_t;

/** @brief 当前轮使能流程的查询和确认状态 */
typedef struct {
    unsigned slot;            /* 当前待确认轮位 */
    uint32_t flags_sequence;  /* 本阶段开始时的状态回包序号 */
    uint32_t started_ms;      /* 当前阶段的起始时刻 */
    uint32_t query_ms;        /* 最近一次成功发出状态查询的时刻 */
    bool queried;             /* 当前阶段已经发出过状态查询 */
    bool confirming;          /* 已下发停车或使能命令 正在等待新状态 */
} arm_check_t;

/* 底盘任务独占 CAN 和 IMU 的调用以及位置积分和动作状态 */
static chassis_status_t state = {
    .mode = CHASSIS_BOOT, .shutdown_pending = true, .arm_failed_slot = CHASSIS_ARM_NO_FAILED_SLOT
};
static bsp_zdt_state_t wheels[MECANUM_WHEEL_COUNT];
static uint8_t wheel_events[MECANUM_WHEEL_COUNT];
static mecanum_motion_t motion;
static chassis_velocity_t velocity_target, velocity_command;
/* 接纳整组轮位反馈后统一推进各轮积分基准 */
static uint32_t position_used[MECANUM_WHEEL_COUNT];
static int64_t last_raw[MECANUM_WHEEL_COUNT];
static uint32_t last_position_ms[MECANUM_WHEEL_COUNT];
static uint32_t sample_ms, last_step_ms, command_ms; /* 最近一组轮位时间 控制周期时间 动作命令时间 */
static uint8_t feedback_failed_slot;
static bool fault_incident_active; /* 本次故障已冻结快照 四轮重新使能后清除 */
static arm_check_t arm;
static bool baseline, can_started, imu_started, imu_aligned;
static uint32_t imu_yaw_sequence;
static float imu_yaw_offset;
/* 上电先停车并失能 发送成功后清除对应轮位 */
static uint8_t stop_mask = ALL_WHEELS;
static uint8_t disable_mask = ALL_WHEELS;
static uint8_t shutdown_slot;

/* 共享锁只保护命令信箱和状态快照 设备收发保持在锁外 */
static osMutexId_t mutex;
static chassis_status_t published = {
    .mode = CHASSIS_BOOT, .shutdown_pending = true, .arm_failed_slot = CHASSIS_ARM_NO_FAILED_SLOT
};
static request_t pending;
static request_kind_t urgent;
static bool processing_request;
static bool cancelled_pending_action;
static chassis_tuning_t active_tuning; /* 动作请求出队时锁定的运行参数 */
static chassis_tuning_t configured_tuning = {
#define CHASSIS_TUNING_FIELD(name, initial, min, max) .name = initial,
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
};

static bool lock_state(void)
{
    return mutex != NULL && osMutexAcquire(mutex, osWaitForever) == osOK;
}

static void unlock_state(void)
{
    (void)osMutexRelease(mutex);
}

static bool shutdown_pending(void)
{
    return stop_mask != 0U || disable_mask != 0U;
}

static bool is_action(request_kind_t kind)
{
    return kind == VELOCITY || kind == LINE || kind == TURN || kind == LINE_THEN_TURN;
}

/**
 * @brief 保存轮位和 IMU 航向诊断快照
 * @param imu 本轮读取的 IMU 快照
 */
static void snapshot_diagnostics(const bsp_imu_state_t *imu)
{
    const uint32_t now = core_can_get_tick_ms();
    state.diagnostics.time_ms = now;
    state.diagnostics.imu_yaw_deg = imu->yaw_deg;
    state.diagnostics.imu_yaw_age_ms = imu->yaw_valid ? now - imu->yaw_ms : UINT32_MAX;
    state.diagnostics.imu_yaw_aligned = imu_aligned &&
                                       state.diagnostics.imu_yaw_age_ms < CHASSIS_IMU_MAX_AGE_MS;
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        const bsp_zdt_state_t *wheel = &wheels[i];
        state.diagnostics.wheels[i] = (chassis_wheel_diagnostic_t){
            .position_age_ms = wheel->position_valid ? now - wheel->position_ms : UINT32_MAX,
            .flags_age_ms = wheel->flags_valid ? now - wheel->flags_ms : UINT32_MAX,
            .address = wheel->address,
            .flags = wheel->flags,
            .faults = wheel->faults,
            .latched_flags = wheel->latched_flags,
            .latched_faults = wheel->latched_faults,
            .events = wheel_events[i]
        };
    }
}

/**
 * @brief 发布本周期的状态和诊断快照
 * @param imu 本轮读取的 IMU 快照
 * @note 故障停机尚未完成时丢弃普通待处理请求
 */
static void publish_state(const bsp_imu_state_t *imu)
{
    snapshot_diagnostics(imu);
    if (lock_state()) {
        state.shutdown_pending = shutdown_pending();
        if (state.mode == CHASSIS_FAULT && state.shutdown_pending) {
            pending.kind = NONE;
        }
        published = state;
        processing_request = false;
        unlock_state();
    }
}

/**
 * @brief 检查当前状态并把请求交给底盘任务
 * @param request 待提交的动作或停车请求
 * @note 停车和失能优先覆盖待处理命令 速度命令允许刷新
 * @return 请求是否被接受
 */
static platform_err_t submit(request_t request)
{
    if (!lock_state()) {
        return mutex == NULL ? PLATFORM_ERR_NOT_INITIALIZED : PLATFORM_ERR_BUSY;
    }

    platform_err_t result = PLATFORM_ERR_BUSY;
    const bool idle = published.phase == CHASSIS_MOTION_IDLE;
    if (request.kind == STOP || request.kind == DISARM) {
        if (urgent != DISARM) {
            urgent = request.kind;
        }
        cancelled_pending_action = cancelled_pending_action || is_action(pending.kind);
        pending.kind = NONE;
        result = PLATFORM_ERR_OK;
    } else if (urgent == NONE && !published.shutdown_pending && !processing_request &&
               (pending.kind == NONE || (pending.kind == VELOCITY && request.kind == VELOCITY))) {
        if (request.kind == ARM) {
            if (published.mode == CHASSIS_DISARMED || published.mode == CHASSIS_FAULT) {
                result = PLATFORM_ERR_OK;
            }
        } else if (request.kind == SET_POSE) {
            if (idle && published.mode != CHASSIS_ARMING) {
                result = PLATFORM_ERR_OK;
            }
        } else if (published.mode == CHASSIS_READY &&
                   (idle || (request.kind == VELOCITY && published.phase == CHASSIS_MOTION_VELOCITY))) {
            const bool needs_world_pose = request.kind == LINE || request.kind == LINE_THEN_TURN;
            result = published.last_error == PLATFORM_ERR_OK && published.odom_valid &&
                     (!needs_world_pose || published.world_pose_set)
                ? PLATFORM_ERR_OK : PLATFORM_ERR_FAIL;
            if (request.kind == VELOCITY &&
                (hypotf(request.velocity.vx_mm_s, request.velocity.vy_mm_s) > configured_tuning.linear_max ||
                 fabsf(request.velocity.wz_deg_s) > configured_tuning.turn_max)) {
                result = PLATFORM_ERR_PARAM;
            }
        }
        if (result == PLATFORM_ERR_OK) {
            pending = request;
        }
    }
    unlock_state();
    return result;
}

/**
 * @brief 取出普通信箱请求并锁定当前动作的运行参数
 * @return 本轮可执行的请求 有优先停车请求时返回空请求
 */
static request_t take_request(void)
{
    request_t request = {0};
    if (lock_state()) {
        if (urgent == NONE) {
            request = pending;
            pending.kind = NONE;
            processing_request = processing_request || request.kind != NONE;
            if (is_action(request.kind)) {
                active_tuning = configured_tuning;
            }
        }
        unlock_state();
    }
    return request;
}

/**
 * @brief 取出优先停车或失能请求并清空普通信箱
 * @return 本轮优先请求或空请求
 */
static request_kind_t take_urgent(void)
{
    request_kind_t request = NONE;
    if (lock_state()) {
        request = urgent;
        if (request != NONE) {
            if (cancelled_pending_action) {
                state.action = CHASSIS_ACTION_CANCELLED;
                cancelled_pending_action = false;
            }
            urgent = NONE;
            pending.kind = NONE;
            processing_request = true;
        }
        unlock_state();
    }
    return request;
}

/**
 * @brief 将反馈断档前的里程计基准和世界系起点作废
 */
static void invalidate_odometry(void)
{
    baseline = false;
    imu_aligned = false;
    state.odom_valid = false;
    state.world_pose_set = false;
    state.imu_heading_used = false;
    state.imu_gyro_used = false;
    state.velocity = (chassis_velocity_t){0};
}

/**
 * @brief 退出当前动作并清零控制输出缓存
 * @param result 动作结束结果 故障结果也可在空闲时写入
 */
static void end_action(chassis_action_result_t result)
{
    if (state.action == CHASSIS_ACTION_RUNNING || result == CHASSIS_ACTION_FAULT) {
        state.action = result;
    }
    state.phase = CHASSIS_MOTION_IDLE;
    velocity_target = (chassis_velocity_t){0};
    velocity_command = (chassis_velocity_t){0};
}

/**
 * @brief 冻结首次故障的轮位和 CAN 诊断快照
 * @param error 触发故障的错误码
 * @param source 触发故障的处理阶段
 * @param slot 异常轮位 无法定位单轮时使用 CHASSIS_ARM_NO_FAILED_SLOT
 * @note 在停车重试和里程计基准作废之前记录
 */
static void record_fault(platform_err_t error, chassis_fault_source_t source, uint8_t slot)
{
    if (fault_incident_active && state.fault.sequence != 0U) return;
    fault_incident_active = true;
    const uint32_t now = core_can_get_tick_ms();
    chassis_fault_snapshot_t *f = &state.fault;
    if (++f->sequence > 999999999U) f->sequence = 1U;
    f->time_ms = now; f->source = source; f->error = error;
    f->mode = state.mode; f->phase = state.phase; f->slot = slot;
    f->baseline_valid = baseline;
    /* 保留旧版协议字段 当前已移除计数跳变判定 */
    f->sample_dt_ms = 0U;
    f->allowed_delta_counts = 0U;
    for (unsigned i = 0; i < MECANUM_WHEEL_COUNT; ++i) {
        const bsp_zdt_state_t *w = &wheels[i];
        f->wheels[i] = (chassis_fault_wheel_t){
            .previous_raw = last_raw[i], .current_raw = w->position_raw,
            .position_valid = w->position_valid, .flags_valid = w->flags_valid,
            .position_age_ms = w->position_valid ? now-w->position_ms : UINT32_MAX,
            .flags_age_ms = w->flags_valid ? now-w->flags_ms : UINT32_MAX,
            .position_sequence = w->position_sequence,
            .previous_ms = last_position_ms[i], .current_ms = w->position_ms,
            .address = w->address, .flags = w->flags, .faults = w->faults
        };
    }
    f->can = (core_can_diag_t){0};
    f->can_valid = core_can_get_diag(EN_CORE_CAN_ZDT, &f->can) == PLATFORM_ERR_OK;
}

/**
 * @brief 记录故障并安排四轮停车和失能
 * @param error 触发故障的错误码
 * @param position_lost 是否需要作废轮位积分基准和世界系起点
 * @param source 触发故障的处理阶段
 * @param slot 异常轮位 无法定位单轮时使用 CHASSIS_ARM_NO_FAILED_SLOT
 */
static void fail_chassis(platform_err_t error, bool position_lost,
                         chassis_fault_source_t source, uint8_t slot)
{
    record_fault(error, source, slot);
    state.last_error = error;
    state.mode = CHASSIS_FAULT;
    end_action(CHASSIS_ACTION_FAULT);
    stop_mask = ALL_WHEELS;
    disable_mask = ALL_WHEELS;
    if (position_lost) {
        invalidate_odometry();
    }
}

/**
 * @brief 轮流重试未完成的停车和失能 一次错误结束本轮发送
 * @return 全部待发命令的发送结果或遇到的首个错误
 */
static platform_err_t finish_shutdown(void)
{
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        const uint8_t slot = shutdown_slot;
        shutdown_slot = (shutdown_slot + 1U) % MECANUM_WHEEL_COUNT;
        const uint8_t bit = (uint8_t)(1U << slot);
        if ((stop_mask & bit) != 0U) {
            const platform_err_t err = bsp_zdt_stop(slot);
            if (err != PLATFORM_ERR_OK) {
                return err;
            }
            stop_mask &= (uint8_t)~bit;
        }
        if ((disable_mask & bit) != 0U) {
            const platform_err_t err = bsp_zdt_disable(slot);
            if (err != PLATFORM_ERR_OK) {
                return err;
            }
            disable_mask &= (uint8_t)~bit;
        }
    }
    return PLATFORM_ERR_OK;
}

/**
 * @brief 取消当前动作并按状态选择停车或停车失能
 * @param request 停车或失能请求
 * @note 就绪且运动中发送整组零速 使能过程中停车同时失能
 */
static void handle_stop(request_kind_t request)
{
    const bool moving = state.phase != CHASSIS_MOTION_IDLE;
    end_action(CHASSIS_ACTION_CANCELLED);
    if (request == DISARM || state.mode == CHASSIS_ARMING) {
        stop_mask = ALL_WHEELS;
        disable_mask = ALL_WHEELS;
        state.mode = CHASSIS_DISARMED;
        state.arm_confirmed_mask = 0U;
        state.arm_failed_slot = CHASSIS_ARM_NO_FAILED_SLOT;
    } else if (state.mode == CHASSIS_READY) {
        if (moving) {
            /* 正常停车用整组零速保留使能 发送失败才进入故障停机 */
            const int16_t zero[MECANUM_WHEEL_COUNT] = {0};
            const platform_err_t err = bsp_zdt_set_group_speed_x10(zero, MECANUM_WHEEL_COUNT,
                                                                   CHASSIS_ZDT_ACCEL);
            if (err != PLATFORM_ERR_OK) {
                fail_chassis(err, true, CHASSIS_FAULT_STOP_TX, CHASSIS_ARM_NO_FAILED_SLOT);
            }
        }
    } else {
        stop_mask = ALL_WHEELS;
    }
}

/**
 * @brief 从四轮位移更新位姿和实测速度
 * @param wheel_mm 按固定轮序输入轮缘位移 单位毫米
 * @param dt 前后两组轮位的最新回包时间差 单位秒
 * @param now 与反馈使用同一时基的当前毫秒数
 * @param imu 最新航向和角速度快照 有效性分别判断
 */
static void integrate_wheels(const float wheel_mm[MECANUM_WHEEL_COUNT], float dt,
                             uint32_t now, const bsp_imu_state_t *imu)
{
    mecanum_delta_t delta = mecanum_forward(wheel_mm);
    state.imu_heading_used = false;
    if (imu->yaw_valid && now - imu->yaw_ms < CHASSIS_IMU_MAX_AGE_MS &&
        (!imu_aligned || imu->yaw_sequence != imu_yaw_sequence)) {
        const float heading = CHASSIS_IMU_YAW_SIGN * imu->yaw_deg;
        if (!imu_aligned) {
            /* 首帧或断流恢复时先对齐航向 保持现有世界系位姿连续 */
            imu_yaw_offset = mecanum_wrap_deg(state.pose.yaw_deg + delta.dyaw_deg - heading);
            imu_aligned = true;
        } else {
            delta.dyaw_deg = mecanum_wrap_deg(heading + imu_yaw_offset - state.pose.yaw_deg);
            state.imu_heading_used = true;
        }
        imu_yaw_sequence = imu->yaw_sequence;
    }

    mecanum_integrate(&state.pose, delta);
    state.imu_gyro_used = imu->gyro_z_valid && now - imu->gyro_z_ms < CHASSIS_IMU_MAX_AGE_MS;
    state.velocity = (chassis_velocity_t){
        delta.dx_mm / dt, delta.dy_mm / dt,
        state.imu_gyro_used ? CHASSIS_IMU_GYRO_SIGN * imu->gyro_z_dps : delta.dyaw_deg / dt
    };
    state.odom_valid = true;
    ++state.odom_sequence;
}

/**
 * @brief 校验整组轮位反馈并更新里程计基准
 * @param now 当前毫秒数
 * @param imu IMU 航向和角速度快照
 * @note 四轮反馈须新鲜且接收时间差在配置范围内 第一组仅建立基准
 * @note 正常积分和位姿重置后的首次建基准均要求四轮位置序号分别更新
 * @note 单轮间隔不足时保留原基准 待各轮达到最短窗口后积分累计位移
 * @note 不按计数增量触发故障 反馈有效期和最小累计窗口仍生效
 */
static void update_odometry(uint32_t now, const bsp_imu_state_t *imu)
{
    uint32_t min_age = UINT32_MAX;
    uint32_t max_age = 0U;
    bool all_new = true;
    if (!imu->yaw_valid || now - imu->yaw_ms >= CHASSIS_IMU_MAX_AGE_MS) {
        imu_aligned = false;
    }
    if (baseline && now - sample_ms >= CHASSIS_WHEEL_TIMEOUT_MS) {
        invalidate_odometry();
    }
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        const uint32_t age = now - wheels[i].position_ms;
        if (!wheels[i].position_valid || age >= CHASSIS_WHEEL_TIMEOUT_MS) {
            return;
        }
        min_age = age < min_age ? age : min_age;
        max_age = age > max_age ? age : max_age;
        all_new = all_new && wheels[i].position_sequence != position_used[i];
    }
    const bool require_new_positions = baseline || state.world_pose_set;
    if (max_age - min_age > CHASSIS_WHEEL_SKEW_MS || (require_new_positions && !all_new)) {
        return;
    }
    const uint32_t latest_ms = now - min_age;
    const uint32_t elapsed = latest_ms - sample_ms;
    if (baseline && elapsed == 0U) {
        return;
    }
    if (baseline) {
        /* 回包集中到达时继续累计轮位增量 直到各轮满足最短积分间隔 */
        for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
            if (wheels[i].position_ms - last_position_ms[i] < CHASSIS_ODOM_MIN_WINDOW_MS) {
                return;
            }
        }
        /* 整组积分使用实际累计窗口 直接采用各轮的原始计数增量 */
        const float dt = (float)elapsed * 0.001f;
        const float mm_per_count = 3.14159265358979323846f * CHASSIS_WHEEL_DIAMETER_MM /
                                   CHASSIS_COUNTS_PER_WHEEL_REV;
        float wheel_mm[MECANUM_WHEEL_COUNT];
        for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
            const float counts = (float)(wheels[i].position_raw - last_raw[i]);
            wheel_mm[i] = counts * mm_per_count;
        }
        integrate_wheels(wheel_mm, dt, now, imu);
    }
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        last_raw[i] = wheels[i].position_raw;
        last_position_ms[i] = wheels[i].position_ms;
        position_used[i] = wheels[i].position_sequence;
    }
    sample_ms = latest_ms;
    baseline = true;
}

/**
 * @brief 检查运行所需的位置反馈和已报告的电机故障
 * @param now 当前毫秒数
 * @param failed_slot 首个异常轮位
 * @return 位置反馈过期或收到电机故障时返回错误
 */
static platform_err_t check_motors(uint32_t now, uint8_t *failed_slot)
{
    platform_err_t result = PLATFORM_ERR_OK;
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        const bsp_zdt_state_t *wheel = &wheels[i];
        const bool position_timeout = !wheel->position_valid || now - wheel->position_ms >= CHASSIS_WHEEL_TIMEOUT_MS;
        if (position_timeout) {
            wheel_events[i] |= CHASSIS_WHEEL_EVENT_POSITION_TIMEOUT;
        }
        if (result == PLATFORM_ERR_OK) {
            if (position_timeout) {
                result = PLATFORM_ERR_TIMEOUT;
                *failed_slot = (uint8_t)i;
            } else if (wheel->faults != 0U) {
                result = PLATFORM_ERR_FAIL;
                *failed_slot = (uint8_t)i;
            }
        }
    }
    return result;
}

/**
 * @brief 建立当前轮的状态回包基准
 * @param slot 待确认的轮位
 * @param now 当前毫秒数
 */
static void prepare_arm_wheel(unsigned slot, uint32_t now)
{
    arm = (arm_check_t){.slot = slot, .started_ms = now, .flags_sequence = wheels[slot].flags_sequence};
}

/**
 * @brief 发起逐轮使能流程
 * @param now 使能流程开始时刻 单位毫秒
 */
static void start_arm(uint32_t now)
{
    state.arm_confirmed_mask = 0U;
    state.arm_failed_slot = CHASSIS_ARM_NO_FAILED_SLOT;
    if (!state.odom_valid) {
        state.last_error = PLATFORM_ERR_BUSY;
        return;
    }

    end_action(CHASSIS_ACTION_CANCELLED);
    state.last_error = PLATFORM_ERR_OK;
    state.mode = CHASSIS_ARMING;
    prepare_arm_wheel(0U, now);
}

/**
 * @brief 先读取当前轮状态 再停车或使能并等待新的确认
 * @param now 当前毫秒数
 * @note 四轮确认后再检查位置反馈和故障状态 通过后进入就绪
 */
static void check_arm(uint32_t now)
{
    const request_kind_t stop = take_urgent();
    if (stop != NONE) {
        handle_stop(stop);
        return;
    }

    const unsigned slot = arm.slot;
    const bsp_zdt_state_t *wheel = &wheels[slot];
    if (now - arm.started_ms >= CHASSIS_ARM_TIMEOUT_MS) {
        wheel_events[slot] |= CHASSIS_WHEEL_EVENT_FLAGS_TIMEOUT;
        state.arm_failed_slot = (uint8_t)slot;
        fail_chassis(PLATFORM_ERR_TIMEOUT, false, CHASSIS_FAULT_ARM_TIMEOUT, (uint8_t)slot);
        return;
    }
    if (!arm.queried || !wheel->flags_valid || wheel->flags_sequence == arm.flags_sequence ||
        now - wheel->flags_ms >= CHASSIS_ARM_FLAGS_MAX_AGE_MS) {
        return;
    }
    if (wheel->faults != 0U || (wheel->flags & (ZDT_FLAG_STALL | ZDT_FLAG_PROTECT)) != 0U) {
        state.arm_failed_slot = (uint8_t)slot;
        fail_chassis(PLATFORM_ERR_FAIL, false, CHASSIS_FAULT_ARM_REPORT, (uint8_t)slot);
        return;
    }

    const bool enabled = (wheel->flags & ZDT_FLAG_ENABLE) != 0U;
    if (!arm.confirming) {
        /* 已使能的轮先停车 未使能的轮只发使能 避免空闲驱动器拒绝停车 */
        platform_err_t err = enabled ? bsp_zdt_stop(slot) : bsp_zdt_enable(slot);
        bsp_zdt_state_t latest;
        if (err == PLATFORM_ERR_OK) {
            err = bsp_zdt_get_state(slot, &latest);
        }
        if (err != PLATFORM_ERR_OK) {
            state.arm_failed_slot = (uint8_t)slot;
            fail_chassis(err, true, CHASSIS_FAULT_ARM_COMMAND, (uint8_t)slot);
            return;
        }
        arm = (arm_check_t){
            .slot = slot, .flags_sequence = latest.flags_sequence,
            .started_ms = core_can_get_tick_ms(), .confirming = true
        };
        return;
    }
    if (!enabled) {
        return;
    }

    state.arm_confirmed_mask |= (uint8_t)(1U << slot);
    if (slot + 1U < MECANUM_WHEEL_COUNT) {
        prepare_arm_wheel(slot + 1U, now);
        return;
    }
    const platform_err_t err = check_motors(now, &state.arm_failed_slot);
    if (err != PLATFORM_ERR_OK) {
        fail_chassis(err, err == PLATFORM_ERR_TIMEOUT,
                     err == PLATFORM_ERR_TIMEOUT ? CHASSIS_FAULT_POSITION_TIMEOUT : CHASSIS_FAULT_MOTOR_REPORT,
                     state.arm_failed_slot);
        return;
    }
    state.mode = CHASSIS_READY;
    fault_incident_active = false;
    state.action = CHASSIS_ACTION_IDLE;
}

/**
 * @brief 在底盘任务中应用命令并记录动作起始状态
 * @param request 从信箱取出的请求
 * @param now 当前毫秒数
 */
static void apply_request(request_t request, uint32_t now)
{
    switch (request.kind) {
    case ARM:
        start_arm(now);
        return;
    case SET_POSE:
        invalidate_odometry();
        /* 保留重置时四轮缓存的序号 等各轮更新以后再建立新基准 */
        for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
            position_used[i] = wheels[i].position_sequence;
        }
        state.pose = request.pose;
        state.world_pose_set = true;
        if (state.mode != CHASSIS_READY) {
            state.last_error = PLATFORM_ERR_OK;
        }
        return;
    case VELOCITY:
    case LINE:
    case TURN:
    case LINE_THEN_TURN:
        break;
    default:
        return;
    }

    if (state.mode == CHASSIS_READY && state.last_error == PLATFORM_ERR_TIMEOUT) {
        state.action = CHASSIS_ACTION_CANCELLED;
        return;
    }
    if (state.mode != CHASSIS_READY || !state.odom_valid ||
        ((request.kind == LINE || request.kind == LINE_THEN_TURN) && !state.world_pose_set)) {
        fail_chassis(PLATFORM_ERR_FAIL, !state.odom_valid, CHASSIS_FAULT_REQUEST_STATE, CHASSIS_ARM_NO_FAILED_SLOT);
        return;
    }
    if (request.kind == VELOCITY) {
        velocity_target = request.velocity;
        state.phase = CHASSIS_MOTION_VELOCITY;
    } else if (request.kind == TURN) {
        mecanum_start_turn(&motion, state.pose, request.dir, (unsigned)active_tuning.settle);
        state.phase = CHASSIS_MOTION_TURN;
    } else {
        const bool absolute = request.kind == LINE_THEN_TURN && request.dir == 0;
        const unsigned settle_samples = request.navigation ? 1U : (unsigned)active_tuning.settle;
        const mecanum_turn_goal_t after = {
            .absolute = absolute,
            .angle_deg = absolute ? request.pose.yaw_deg : (float)request.dir * 90.0f,
            .settle_samples = settle_samples
        };
        const float travel_yaw = request.navigation ? request.travel_yaw_deg : state.pose.yaw_deg;
        const unsigned line_settle_samples = request.kind == LINE_THEN_TURN ? 1U : settle_samples;
        mecanum_start_line(&motion, state.pose, request.pose.x_mm, request.pose.y_mm, travel_yaw, after,
                           line_settle_samples);
        state.phase = CHASSIS_MOTION_LINE;
    }
    command_ms = now;
    state.last_error = PLATFORM_ERR_OK;
    ++state.action_sequence;
    state.action = CHASSIS_ACTION_RUNNING;
}

/**
 * @brief 生成本拍轮速并通过 ZDT 多电机命令同步下发
 * @param now 当前毫秒数 用于命令超时判断
 * @param dt 速度规划所用间隔 单位秒
 * @param new_feedback 本拍是否成功更新了里程计
 * @note 到位时先成功发送整组零速再发布动作完成
 */
static void send_motion(uint32_t now, float dt, bool new_feedback)
{
    if (state.phase == CHASSIS_MOTION_IDLE) {
        return;
    }
    const bool manual = state.phase == CHASSIS_MOTION_VELOCITY;
    const uint32_t timeout = manual ? CHASSIS_COMMAND_TIMEOUT_MS : CHASSIS_ACTION_TIMEOUT_MS;
    if (!state.odom_valid) {
        fail_chassis(PLATFORM_ERR_TIMEOUT, true, CHASSIS_FAULT_MOTION_ODOM, CHASSIS_ARM_NO_FAILED_SLOT);
        return;
    }
    if (now - command_ms >= timeout) {
        handle_stop(STOP);
        return;
    }

    bool done = false;
    if (manual) {
        velocity_command = mecanum_ramp(&active_tuning, velocity_command, velocity_target, dt);
    } else {
        done = mecanum_motion_step(&active_tuning, &motion, state.pose, state.velocity,
                                    new_feedback, dt, &velocity_command);
        state.phase = motion.phase;
    }
    const request_kind_t stop = take_urgent();
    if (stop != NONE) {
        handle_stop(stop);
        return;
    }

    int16_t speed_x10[MECANUM_WHEEL_COUNT];
    mecanum_inverse(velocity_command, speed_x10);
    const platform_err_t err = bsp_zdt_set_group_speed_x10(speed_x10, MECANUM_WHEEL_COUNT,
                                                           CHASSIS_ZDT_ACCEL);
    if (err != PLATFORM_ERR_OK) {
        fail_chassis(err, true, CHASSIS_FAULT_MOTION_TX, CHASSIS_ARM_NO_FAILED_SLOT);
    } else if (done) {
        end_action(CHASSIS_ACTION_DONE);
    }
}

/**
 * @brief 每轮请求位置 仅在使能确认时请求当前轮状态
 * @param now 当前毫秒数
 * @return 遇到发送错误时结束本轮查询并返回该错误
 */
static platform_err_t request_feedback(uint32_t now)
{
    feedback_failed_slot = CHASSIS_ARM_NO_FAILED_SLOT;
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT; ++i) {
        const bool query_arm = state.mode == CHASSIS_ARMING && i == arm.slot &&
                               (!arm.queried || now - arm.query_ms >= CHASSIS_ARM_FLAGS_PERIOD_MS);
        platform_err_t err = bsp_zdt_request_position(i);
        if (err == PLATFORM_ERR_OK && query_arm) {
            err = bsp_zdt_request_flags(i);
            if (err == PLATFORM_ERR_OK) {
                arm.queried = true;
                arm.query_ms = now;
            }
        }
        if (err != PLATFORM_ERR_OK) {
            feedback_failed_slot = (uint8_t)i;
            wheel_events[i] |= CHASSIS_WHEEL_EVENT_QUERY_TX;
            if (state.mode == CHASSIS_ARMING) {
                state.arm_failed_slot = (uint8_t)i;
            }
            return err;
        }
    }
    return PLATFORM_ERR_OK;
}

/**
 * @brief 维护 IMU 接收并读取本轮反馈
 * @return 航向和角速度快照 各自通过有效标志判断能否使用
 */
static bsp_imu_state_t read_imu(void)
{
    bsp_imu_state_t imu = {0};
    if (!imu_started) {
        imu_started = bsp_imu_init() == PLATFORM_ERR_OK;
    }
    if (imu_started && bsp_imu_poll() == PLATFORM_ERR_OK) {
        (void)bsp_imu_get_state(&imu);
    }
    return imu;
}

/**
 * @brief 优先处理停车 再更新反馈 执行动作和请求下一组反馈
 * @param imu 本轮读取的 IMU 快照
 */
static void run_cycle(const bsp_imu_state_t *imu)
{
    if (!can_started) {
        state.last_error = bsp_zdt_init();
        can_started = state.last_error == PLATFORM_ERR_OK;
        if (!can_started) {
            record_fault(state.last_error, CHASSIS_FAULT_INIT, CHASSIS_ARM_NO_FAILED_SLOT);
            state.mode = CHASSIS_FAULT;
            return;
        }
    }
    const request_kind_t stop = take_urgent();
    if (stop != NONE) {
        handle_stop(stop);
    }
    if (shutdown_pending()) {
        const platform_err_t err = finish_shutdown();
        if (err != PLATFORM_ERR_OK) {
            if (state.mode != CHASSIS_FAULT && disable_mask == 0U) {
                disable_mask = ALL_WHEELS;
            }
            state.last_error = err;
            record_fault(err, CHASSIS_FAULT_SHUTDOWN, (uint8_t)((shutdown_slot + MECANUM_WHEEL_COUNT - 1U) % MECANUM_WHEEL_COUNT));
            state.mode = CHASSIS_FAULT;
            end_action(CHASSIS_ACTION_FAULT);
            invalidate_odometry();
            return;
        }
        if (state.mode == CHASSIS_BOOT) {
            state.mode = CHASSIS_DISARMED;
        }
    }

    platform_err_t err = bsp_zdt_poll();
    uint8_t read_slot = CHASSIS_ARM_NO_FAILED_SLOT;
    for (unsigned i = 0U; i < MECANUM_WHEEL_COUNT && err == PLATFORM_ERR_OK; ++i) {
        err = bsp_zdt_get_state(i, &wheels[i]);
        if (err != PLATFORM_ERR_OK) read_slot = (uint8_t)i;
    }
    if (err != PLATFORM_ERR_OK) {
        fail_chassis(err, true, read_slot == CHASSIS_ARM_NO_FAILED_SLOT ? CHASSIS_FAULT_CAN_POLL : CHASSIS_FAULT_WHEEL_READ, read_slot);
        return;
    }

    const uint32_t now = core_can_get_tick_ms();
    /* 限制速度规划的周期步长 里程计仍按轮位回包时间积分 */
    const float dt = fminf((float)(now - last_step_ms), 2.0f * CHASSIS_PERIOD_MS) * 0.001f;
    last_step_ms = now;
    const uint32_t previous_sequence = state.odom_sequence;
    update_odometry(now, imu);
    if (state.mode == CHASSIS_READY) {
        uint8_t failed_slot = CHASSIS_ARM_NO_FAILED_SLOT;
        err = check_motors(now, &failed_slot);
        if (err != PLATFORM_ERR_OK) {
            fail_chassis(err, err == PLATFORM_ERR_TIMEOUT,
                         err == PLATFORM_ERR_TIMEOUT ? CHASSIS_FAULT_POSITION_TIMEOUT : CHASSIS_FAULT_MOTOR_REPORT, failed_slot);
            return;
        }
        state.last_error = PLATFORM_ERR_OK;
    } else if (state.mode == CHASSIS_ARMING) {
        if (!state.odom_valid) {
            fail_chassis(PLATFORM_ERR_TIMEOUT, true, CHASSIS_FAULT_ARM_ODOM, CHASSIS_ARM_NO_FAILED_SLOT);
            return;
        }
        check_arm(now);
    }

    if (!shutdown_pending()) {
        apply_request(take_request(), now);
    }
    if (!shutdown_pending()) {
        send_motion(now, dt, state.odom_sequence != previous_sequence);
    }
    const request_kind_t late_stop = take_urgent();
    if (late_stop != NONE) {
        handle_stop(late_stop);
    }
    if (!shutdown_pending()) {
        err = request_feedback(now);
        if (err != PLATFORM_ERR_OK) {
            fail_chassis(err, true, CHASSIS_FAULT_QUERY_TX, feedback_failed_slot);
        }
    }
}

platform_err_t chassis_init(void)
{
    if (mutex != NULL) {
        return PLATFORM_ERR_OK;
    }
    mutex = osMutexNew(NULL);
    return mutex != NULL ? PLATFORM_ERR_OK : PLATFORM_ERR_NO_MEMORY;
}

void chassis_step(void)
{
    if (mutex != NULL) {
        const bsp_imu_state_t imu = read_imu();
        run_cycle(&imu);
        publish_state(&imu);
    }
}

void chassis_receive_poll(void)
{
    if (!can_started) return;
    const platform_err_t err = bsp_zdt_poll();
    if (err != PLATFORM_ERR_OK) {
        fail_chassis(err, true, CHASSIS_FAULT_CAN_POLL, CHASSIS_ARM_NO_FAILED_SLOT);
    }
}

platform_err_t chassis_arm(void)
{
    return submit((request_t){.kind = ARM});
}

platform_err_t chassis_disarm(void)
{
    return submit((request_t){.kind = DISARM});
}

platform_err_t chassis_stop(void)
{
    return submit((request_t){.kind = STOP});
}

platform_err_t chassis_set_velocity(float vx, float vy, float wz)
{
    if (!isfinite(vx) || !isfinite(vy) || !isfinite(wz)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){.kind = VELOCITY, .velocity = {vx, vy, wz}});
}

static bool valid_xy(float x_mm, float y_mm)
{
    return fabsf(x_mm) < FLT_MAX * 0.25f && fabsf(y_mm) < FLT_MAX * 0.25f;
}

platform_err_t chassis_set_pose(float x_mm, float y_mm, float yaw_deg)
{
    if (!valid_xy(x_mm, y_mm) || !isfinite(yaw_deg)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){.kind = SET_POSE, .pose = {x_mm, y_mm, mecanum_wrap_deg(yaw_deg)}});
}

platform_err_t chassis_move_to(float x_mm, float y_mm)
{
    if (!valid_xy(x_mm, y_mm)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){.kind = LINE, .pose = {x_mm, y_mm, 0.0f}});
}

static bool valid_turn(chassis_turn_t dir)
{
    return dir == CHASSIS_LEFT || dir == CHASSIS_RIGHT;
}

platform_err_t chassis_turn_90(chassis_turn_t dir)
{
    if (!valid_turn(dir)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){.kind = TURN, .dir = dir});
}

platform_err_t chassis_move_then_turn_90(float x_mm, float y_mm, chassis_turn_t dir)
{
    if (!valid_xy(x_mm, y_mm) || !valid_turn(dir)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){.kind = LINE_THEN_TURN, .pose = {x_mm, y_mm, 0.0f}, .dir = dir});
}

platform_err_t chassis_move_to_heading(float x_mm, float y_mm, float yaw_deg)
{
    if (!valid_xy(x_mm, y_mm) || !isfinite(yaw_deg)) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){
        .kind = LINE_THEN_TURN, .pose = {x_mm, y_mm, mecanum_wrap_deg(yaw_deg)}
    });
}

platform_err_t chassis_follow_segment(float x_mm, float y_mm, float travel_yaw_deg,
                                       bool turn_at_end, float end_yaw_deg)
{
    if (!valid_xy(x_mm, y_mm) || !isfinite(travel_yaw_deg) || (turn_at_end && !isfinite(end_yaw_deg))) {
        return PLATFORM_ERR_PARAM;
    }
    return submit((request_t){
        .kind = turn_at_end ? LINE_THEN_TURN : LINE,
        .pose = {x_mm, y_mm, turn_at_end ? mecanum_wrap_deg(end_yaw_deg) : 0.0f},
        .travel_yaw_deg = travel_yaw_deg,
        .navigation = true
    });
}

platform_err_t chassis_get_status(chassis_status_t *out)
{
    if (out == NULL) {
        return PLATFORM_ERR_PARAM;
    }
    if (!lock_state()) {
        return mutex == NULL ? PLATFORM_ERR_NOT_INITIALIZED : PLATFORM_ERR_BUSY;
    }
    *out = published;
    unlock_state();
    return PLATFORM_ERR_OK;
}

platform_err_t chassis_get_tuning(chassis_tuning_t *out)
{
    if (out == NULL) {
        return PLATFORM_ERR_PARAM;
    }
    if (!lock_state()) {
        return mutex == NULL ? PLATFORM_ERR_NOT_INITIALIZED : PLATFORM_ERR_BUSY;
    }
    *out = configured_tuning;
    unlock_state();
    return PLATFORM_ERR_OK;
}

platform_err_t chassis_set_tuning(const chassis_tuning_t *tuning)
{
    if (tuning == NULL || truncf(tuning->settle) != tuning->settle ||
        tuning->turn_brake_margin <= tuning->turn_yaw_tol) {
        return PLATFORM_ERR_PARAM;
    }
#define CHASSIS_TUNING_FIELD(name, initial, min, max) \
    if (!(tuning->name >= (min) && tuning->name <= (max))) { return PLATFORM_ERR_PARAM; }
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
    if (!lock_state()) {
        return mutex == NULL ? PLATFORM_ERR_NOT_INITIALIZED : PLATFORM_ERR_BUSY;
    }
    const bool idle = published.phase == CHASSIS_MOTION_IDLE &&
                      (published.mode == CHASSIS_DISARMED || published.mode == CHASSIS_READY) &&
                      !published.shutdown_pending && !processing_request &&
                      pending.kind == NONE && urgent == NONE;
    if (idle) {
        configured_tuning = *tuning;
    }
    unlock_state();
    return idle ? PLATFORM_ERR_OK : PLATFORM_ERR_BUSY;
}
