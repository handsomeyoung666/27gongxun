#include "cmsis_os2.h"
#include "stubs.h"
#include "board_chassis_config.h"
#include <assert.h>
#include <stdio.h>
uint32_t test_now;
unsigned test_motion_calls;
chassis_mode_t test_mode=CHASSIS_DISARMED;
chassis_fault_summary_t test_fault;

/* The route executor receives completion only when the test advances the fake chassis. */
static bool simulate_drive;
static chassis_pose_t drive_pose;
static chassis_action_result_t drive_action;
static uint32_t drive_sequence;
chassis_pose_t test_drive_target;
float test_drive_travel_yaw;
bool test_drive_queued, test_drive_turn;

void test_drive_begin(void) {
    simulate_drive=true;
    test_mode=CHASSIS_DISARMED;
    drive_pose=(chassis_pose_t){125.0f,-25.2f,9.0f};
    drive_action=CHASSIS_ACTION_IDLE;
    test_drive_queued=false;
}

void test_drive_set_yaw(float yaw_deg) {
    assert(simulate_drive);
    drive_pose.yaw_deg=yaw_deg;
}

void test_drive_finish(void) {
    assert(test_drive_queued);
    drive_pose=test_drive_target;
    ++drive_sequence;
    drive_action=CHASSIS_ACTION_DONE;
    test_drive_queued=false;
}
static int locks[8];
static unsigned mutex_count;
osMutexId_t osMutexNew(const osMutexAttr_t *attr){(void)attr;assert(mutex_count<8U);return &locks[mutex_count++];}
int osMutexAcquire(osMutexId_t id,uint32_t ticks){(void)ticks;int *locked=id;assert(!*locked);*locked=1;return osOK;}
int osMutexRelease(osMutexId_t id){int *locked=id;assert(*locked);*locked=0;return osOK;}
uint32_t osKernelGetTickFreq(void){return 1000;}
void osDelay(uint32_t ticks){test_now+=ticks;}
uint32_t HAL_GetTick(void){return test_now;}
bool host_uart_write(const char *data,size_t size){fwrite(data,1,size,stdout);fflush(stdout);return true;}
bool host_uart_log_busy(void){return false;}
bool host_uart_start_log(const char *data,size_t size){return host_uart_write(data,size);}
bool host_uart_faulted(void){return false;}
bool host_uart_restart(void){return true;}
bool host_uart_read(uint8_t *byte){(void)byte;return false;}
platform_err_t chassis_get_status(chassis_status_t *out){*out=(chassis_status_t){.mode=test_mode,.phase=CHASSIS_MOTION_IDLE,.odom_valid=true,.world_pose_set=true,.pose=simulate_drive?drive_pose:(chassis_pose_t){125,-25.2f,9},.action=drive_action,.action_sequence=drive_sequence,.odom_sequence=test_now,.arm_failed_slot=255,.fault=test_fault};return PLATFORM_ERR_OK;}
platform_err_t chassis_get_tuning(chassis_tuning_t *out){
    *out=(chassis_tuning_t){
#define CHASSIS_TUNING_FIELD(name, initial, min, max) .name=initial,
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
    };return PLATFORM_ERR_OK;
}
platform_err_t chassis_set_tuning(const chassis_tuning_t *out){(void)out;return PLATFORM_ERR_OK;}
platform_err_t chassis_arm(void){test_motion_calls++;test_mode=simulate_drive?CHASSIS_ARMING:CHASSIS_READY;drive_action=CHASSIS_ACTION_IDLE;return PLATFORM_ERR_OK;}
platform_err_t chassis_disarm(void){test_motion_calls++;test_mode=CHASSIS_DISARMED;return PLATFORM_ERR_OK;}
platform_err_t chassis_stop(void){
    test_motion_calls++;
    if(simulate_drive){test_drive_queued=false;drive_action=CHASSIS_ACTION_CANCELLED;if(test_mode==CHASSIS_ARMING)test_mode=CHASSIS_DISARMED;}
    return PLATFORM_ERR_OK;
}
platform_err_t chassis_set_pose(float x,float y,float z){
    if(simulate_drive)drive_pose=(chassis_pose_t){x,y,z};
    test_motion_calls++;return PLATFORM_ERR_OK;
}
static platform_err_t queue_drive(float x,float y,float yaw,bool turn){
    assert(test_mode==CHASSIS_READY&&!test_drive_queued);
    test_drive_target=(chassis_pose_t){x,y,yaw};
    test_drive_travel_yaw=drive_pose.yaw_deg;
    test_drive_turn=turn;test_drive_queued=true;
    test_motion_calls++;return PLATFORM_ERR_OK;
}
platform_err_t chassis_set_velocity(float x,float y,float z){return chassis_set_pose(x,y,z);}
platform_err_t chassis_move_to(float x,float y){return simulate_drive?queue_drive(x,y,drive_pose.yaw_deg,false):chassis_set_pose(x,y,0);}
platform_err_t chassis_turn_90(chassis_turn_t dir){return chassis_set_pose(0,0,(float)dir);}

platform_err_t chassis_follow_segment(float x,float y,float travel_yaw,bool turn,float end_yaw){
    const platform_err_t result=queue_drive(x,y,turn?end_yaw:travel_yaw,turn);
    test_drive_travel_yaw=travel_yaw;
    return result;
}

/* Auxiliary test hardware; every API asserts slots 4/5, never chassis slots. */
bsp_zdt_state_t test_aux[2];unsigned test_aux_flags_queries[2],test_aux_sends[2];int test_aux_last_op[2];bool test_aux_no_flags,test_aux_no_position;
int32_t test_aux_last_pulse[2];
uint16_t test_aux_last_rpm_x10[2];
uint8_t test_aux_last_accel[2];
unsigned test_aux_fail_stop[2],test_aux_fail_disable[2];
static int axis(uint32_t slot){assert(slot==4||slot==5);return (int)slot-4;}
platform_err_t bsp_zdt_get_state(uint32_t slot,bsp_zdt_state_t *out){*out=test_aux[axis(slot)];return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_enable(uint32_t slot){int i=axis(slot);test_aux_sends[i]++;test_aux_last_op[i]=1;test_aux[i].flags|=ZDT_FLAG_ENABLE;return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_disable(uint32_t slot){int i=axis(slot);test_aux_sends[i]++;test_aux_last_op[i]=2;if(test_aux_fail_disable[i]){test_aux_fail_disable[i]--;return PLATFORM_ERR_BUSY;}test_aux[i].flags&=~ZDT_FLAG_ENABLE;return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_stop(uint32_t slot){int i=axis(slot);test_aux_sends[i]++;test_aux_last_op[i]=3;if(test_aux_fail_stop[i]){test_aux_fail_stop[i]--;return PLATFORM_ERR_BUSY;}return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_set_speed_x10(uint32_t slot,int16_t speed,uint8_t accel){(void)accel;assert(speed>=-3000&&speed<=3000);int i=axis(slot);test_aux_sends[i]++;test_aux_last_op[i]=4;return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_run_position(uint32_t slot,zdt_pos_mode_t mode,int32_t pulse,uint16_t rpm,uint8_t accel)
{
    assert(mode<=2&&rpm>0&&rpm<=3000);
    const int i=axis(slot);
    test_aux_sends[i]++;
    test_aux_last_op[i]=5;
    test_aux_last_pulse[i]=pulse;
    test_aux_last_rpm_x10[i]=rpm;
    test_aux_last_accel[i]=accel;
    return PLATFORM_ERR_OK;
}
platform_err_t bsp_zdt_request_position(uint32_t slot){int i=axis(slot);if(!test_aux_no_position){test_aux[i].position_valid=true;test_aux[i].position_ms=test_now;test_aux[i].position_sequence++;}return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_request_flags(uint32_t slot){int i=axis(slot);test_aux_flags_queries[i]++;if(!test_aux_no_flags){test_aux[i].flags_valid=true;test_aux[i].flags_ms=test_now;test_aux[i].flags_sequence++;}return PLATFORM_ERR_OK;}
