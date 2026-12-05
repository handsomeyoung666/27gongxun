#include "arm_service.h"
#include "aux_motor_service.h"
#include "field_map.h"
#include "navigation_service.h"
#include "stubs.h"
#include <assert.h>
#include <stdio.h>

static void pump(uint32_t duration)
{
    for (uint32_t elapsed = 0U; elapsed < duration; elapsed += 10U) {
        test_now += 10U;
        aux_motor_process(test_now);
        arm_service_process_r();
        arm_service_process();
        nav_service_process(test_now);
    }
}

static nav_run_status_t run_state(uint32_t id)
{
    nav_run_status_t status;
    assert(nav_service_get_run(id, &status) == PLATFORM_ERR_OK);
    return status;
}

static void drive_to_station(uint32_t id)
{
    test_drive_begin();
    assert(chassis_set_pose(0.0f, 0.0f, -180.0f) == PLATFORM_ERR_OK);
    const nav_scene_header_t header = {
        .scene_id = id, .map_checksum = field_map_checksum(), .zone = 1U,
        .coordinate_frame = NAV_COORD_ODOM, .robot = {300.0, 270.0, 10.0, -180.0}
    };
    assert(nav_service_begin(&header, test_now) == PLATFORM_ERR_OK);
    assert(nav_service_commit(id, nav_service_scene_checksum(&header, NULL), test_now) == PLATFORM_ERR_OK);
    assert(nav_service_request_plan(id, 1U, FIELD_NODE_RAW, test_now) == PLATFORM_ERR_OK);
    pump(150U);
    assert(nav_service_start_run(id, test_now) == PLATFORM_ERR_OK);
    test_mode = CHASSIS_READY;
    pump(50U);
    for (unsigned i = 0; i < 20U && run_state(id).state != NAV_RUN_WAIT_ARM; ++i) {
        assert(test_drive_queued && !arm_service_is_busy());
        test_drive_finish();
        pump(50U);
    }
    const nav_run_status_t status = run_state(id);
    assert(status.state == NAV_RUN_WAIT_ARM && status.stage == 1U);
    assert(arm_service_is_busy() && !test_drive_queued);
}

int main(void)
{
    assert(nav_service_init() == PLATFORM_ERR_OK);
    assert(aux_motor_init() == PLATFORM_ERR_OK);
    assert(arm_service_init() == PLATFORM_ERR_OK);
    pump(700U);
    drive_to_station(1U);
    assert(nav_service_start_run(1U, test_now) == PLATFORM_ERR_OK);
    pump(100U);
    assert(run_state(1U).state == NAV_RUN_WAIT_ARM && !test_drive_queued);
    pump(400U);
    assert(run_state(1U).state == NAV_RUN_WAIT && run_state(1U).stage == 2U && test_drive_queued);
    for (unsigned i = 0; i < 20U && test_drive_queued; ++i) {
        test_drive_finish();
        pump(80U);
    }
    const nav_run_status_t failed = run_state(1U);
    assert(failed.state == NAV_RUN_ERROR && failed.stage == 2U && failed.error == PLATFORM_ERR_TIMEOUT);
    assert(!test_drive_queued);

    nav_service_cancel(NAV_E_SESSION);
    drive_to_station(2U);
    nav_service_cancel(NAV_E_CANCELLED);
    pump(100U);
    assert(run_state(2U).state == NAV_RUN_CANCELLED && !test_drive_queued);
    arm_status_t arm;
    assert(arm_service_get_state(&arm) == PLATFORM_ERR_OK && arm.phase == ARM_STOPPED);
    puts("PASS station: arrive, wait for arm, resume on completion, abort on timeout or cancellation");
    return 0;
}
