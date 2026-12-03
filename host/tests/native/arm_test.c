#include "arm_service.h"
#include "aux_motor_service.h"
#include "board_arm_config.h"
#include "m8010_diag.h"
#include "navigation_service.h"
#include "stubs.h"
#include <assert.h>
#include <math.h>

extern int32_t test_r_counts;
extern int16_t test_r_speed;
extern unsigned test_r_mode;
extern bool test_r_follow;
extern int32_t test_aux_last_pulse[2];
extern uint16_t test_aux_last_rpm_x10[2];
extern uint8_t test_aux_last_accel[2];

static arm_status_t state(void)
{
    arm_status_t value;
    assert(arm_service_get_state(&value) == PLATFORM_ERR_OK);
    return value;
}

static void run_for(uint32_t duration)
{
    const uint32_t deadline = test_now + duration;
    while (test_now < deadline) {
        test_now += 10U;
        aux_motor_process(test_now);
        arm_service_process_r();
        arm_service_process();
    }
}

int main(void)
{
    static const arm_step_t group[] = {
        {.kind = ARM_STEP_R, .target.angle_deg = 20.0f, .timeout_ms = 2000U},
        {.kind = ARM_STEP_WAIT, .target.wait_ms = 50U}
    };
    assert(nav_service_init() == PLATFORM_ERR_OK);
    assert(aux_motor_init() == PLATFORM_ERR_OK);
    assert(arm_service_init() == PLATFORM_ERR_OK);
    assert(arm_service_start_group(group, 2U) == PLATFORM_ERR_NOT_INITIALIZED);

    test_aux[0].position_raw = 20000;
    test_aux[1].position_raw = -30000;
    const int32_t boot_counts = test_r_counts;
    run_for(700U);
    arm_status_t arm = state();
    assert(arm.phase == ARM_READY && arm.reference_valid);
    assert(arm.x_valid && arm.z_valid && arm.r_valid);
    assert(arm.x_raw == 0 && arm.z_raw == 0 && arm.r_deg == 0.0f);
    assert(test_r_counts == boot_counts && test_r_mode == 0U);
    assert(test_aux_sends[0] == 1U && test_aux_sends[1] == 1U);
    assert(test_aux_last_op[0] == 3 && test_aux_last_op[1] == 3);

    if (ARM_X_PULSES_PER_REV == 0U) {
        const arm_step_t incomplete[] = {
            group[0],
            {.kind = ARM_STEP_X, .target.position_pulse = 100, .speed_x10 = 100U, .timeout_ms = 1000U}
        };
        assert(arm_service_start_group(incomplete, 2U) == PLATFORM_ERR_NOT_INITIALIZED);
        assert(state().phase == ARM_READY);
    }

    assert(arm_service_start_group(group, 2U) == PLATFORM_ERR_OK);
    assert(!arm_service_manual_begin());
    run_for(30U);
    assert(state().phase == ARM_RUNNING && state().step_index == 0U && test_r_mode == 1U);
    run_for(970U);
    arm = state();
    assert(arm.phase == ARM_DONE && arm.step_index == 2U);
    assert(fabsf(arm.r_deg - 20.0f) <= 0.01f);

    arm_service_stop();
    run_for(100U);
    assert(state().phase == ARM_STOPPED && test_r_mode == 0U);

    /* 用上位机重设 R 轴时 X/Z 仍使用开机采集的坐标。 */
    test_aux[0].position_raw += 2500;
    assert(arm_service_manual_begin());
    assert(m8010_diag_open(ARM_R_ID, ARM_R_DIRECTION) == PLATFORM_ERR_OK);
    arm_service_manual_end(true);
    run_for(300U);
    arm = state();
    assert(arm.phase == ARM_READY && arm.x_raw == 2500 && fabsf(arm.r_deg) <= 0.01f);

    /* 速度降到阈值并持续停稳后推进 即使实际角度还在原处。 */
    test_r_follow = false;
    test_r_speed = -50; /* 反馈约为 -11.1 度每秒 */
    assert(arm_service_start_group(group, 2U) == PLATFORM_ERR_OK);
    run_for(800U);
    assert(state().phase == ARM_RUNNING && state().step_index == 0U);
    test_r_speed = -28; /* 反馈约为 -6.2 度每秒 */
    run_for(140U);
    assert(state().step_index == 0U);
    run_for(120U);
    arm = state();
    assert(arm.phase == ARM_DONE && arm.step_index == 2U && fabsf(arm.r_deg) <= 0.01f);

    test_r_speed = -50;
    assert(arm_service_start_group(group, 2U) == PLATFORM_ERR_OK);
    run_for(2200U);
    test_r_speed = 0;
    arm = state();
    assert(arm.phase == ARM_FAULT && arm.error == PLATFORM_ERR_TIMEOUT);
    assert(arm.step_index == 0U && test_r_mode == 0U);

    if (ARM_X_PULSES_PER_REV != 0U && ARM_Z_PULSES_PER_REV != 0U) {
        static const arm_step_t axes[] = {
            {.kind = ARM_STEP_X, .target.position_pulse = ARM_X_PULSES_PER_REV, .timeout_ms = 1200U},
            {.kind = ARM_STEP_Z, .target.position_pulse = -(int32_t)ARM_Z_PULSES_PER_REV,
             .speed_x10 = 100U, .accel = 75U, .timeout_ms = 1200U},
        };
        /* X 已在半圈处 目标为相对上电零点的一圈 因此只应再走半圈。 */
        test_aux[0].position_raw = 20000 + ARM_XZ_RAW_PER_REV / 2;
        run_for(250U);
        assert(arm_service_start_group(axes, 2U) == PLATFORM_ERR_OK);
        run_for(250U);
        assert(test_aux_last_pulse[0] == (int32_t)((ARM_X_PULSES_PER_REV + 1U) / 2U));
        assert(test_aux_last_rpm_x10[0] == ZDT_RPM_X10_MAX && test_aux_last_accel[0] == ZDT_ACCEL_MAX);
        assert(test_aux_last_pulse[1] == 0 && state().step_index == 0U);
        test_aux[0].position_raw = 20000 + ARM_XZ_RAW_PER_REV;
        test_aux[0].flags |= ZDT_FLAG_REACHED;
        run_for(350U);
        assert(test_aux_last_pulse[1] == -(int32_t)ARM_Z_PULSES_PER_REV);
        assert(test_aux_last_rpm_x10[1] == 100U && test_aux_last_accel[1] == 75U);
        assert(state().step_index == 1U);
        test_aux[1].position_raw = -30000 - ARM_XZ_RAW_PER_REV;
        test_aux[1].flags |= ZDT_FLAG_REACHED;
        run_for(350U);
        assert(state().phase == ARM_DONE && state().step_index == 2U);
    }
    if (ARM_GRIP_SPEED != 0U) {
        static const arm_step_t grip[] = {{.kind = ARM_STEP_GRIP_CLOSE, .timeout_ms = 500U}};
        assert(arm_service_start_group(grip, 1U) == PLATFORM_ERR_OK);
        run_for(100U);
        arm = state();
        assert(arm.phase == ARM_DONE && arm.step_index == 1U);
        assert(arm.grip_valid && arm.grip_position == ARM_GRIP_CLOSE_POSITION);
    }
    return 0;
}
