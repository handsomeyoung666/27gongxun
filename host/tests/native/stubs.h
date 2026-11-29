#include "chassis_service.h"
extern uint32_t test_now;
extern unsigned test_motion_calls;
extern chassis_mode_t test_mode;
extern chassis_fault_snapshot_t test_fault;
extern chassis_pose_t test_drive_target;
extern float test_drive_travel_yaw;
extern bool test_drive_queued, test_drive_turn;
void test_drive_begin(void);
void test_drive_finish(void);
void test_drive_set_yaw(float yaw_deg);

#include "zdt_motor_adaption.h"
extern bsp_zdt_state_t test_aux[2];
extern unsigned test_aux_flags_queries[2],test_aux_sends[2];
extern int test_aux_last_op[2];
extern bool test_aux_no_flags,test_aux_no_position;
extern unsigned test_aux_fail_stop[2],test_aux_fail_disable[2];
