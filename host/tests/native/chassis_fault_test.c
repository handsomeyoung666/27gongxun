/* Actual chassis service with fault injection, no physical hardware. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "chassis_service.c"
static uint32_t clock_ms;
static bsp_zdt_state_t fake_wheels[4];
static platform_err_t poll_error, motion_error, shutdown_error;
static int query_error_slot=-1, stale_slot=-1, frozen_sequence_slot=-1;
static unsigned flags_queries;
static unsigned recovery_attempts;
static unsigned group_sends;
static bool last_group_zero;
static int mutex_marker;
osMutexId_t osMutexNew(const osMutexAttr_t *a){(void)a;return &mutex_marker;}
int osMutexAcquire(osMutexId_t m,uint32_t t){(void)m;(void)t;return osOK;}
int osMutexRelease(osMutexId_t m){(void)m;return osOK;}
uint32_t core_can_get_tick_ms(void){return clock_ms;}
platform_err_t bsp_zdt_init(void){return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_poll(void){return poll_error;}
platform_err_t bsp_zdt_recover(void){recovery_attempts++;return poll_error;}
platform_err_t bsp_zdt_get_state(uint32_t i,bsp_zdt_state_t *out){assert(i<4);*out=fake_wheels[i];return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_stop(uint32_t i){assert(i<4);return shutdown_error;}
platform_err_t bsp_zdt_disable(uint32_t i){assert(i<4);return shutdown_error;}
platform_err_t bsp_zdt_enable(uint32_t i){assert(i<4);return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_set_group_speed_x10(const int16_t *s,uint32_t n,uint8_t a){(void)a;assert(n==4);group_sends++;last_group_zero=true;for(unsigned i=0;i<n;i++)if(s[i])last_group_zero=false;return motion_error;}
platform_err_t bsp_zdt_request_position(uint32_t i){assert(i<4);if((int)i==query_error_slot)return PLATFORM_ERR_FAIL;if((int)i!=stale_slot){fake_wheels[i].position_valid=true;fake_wheels[i].position_ms=clock_ms;if((int)i!=frozen_sequence_slot)fake_wheels[i].position_sequence++;}return PLATFORM_ERR_OK;}
platform_err_t bsp_zdt_request_flags(uint32_t i){assert(i<4);flags_queries++;fake_wheels[i].flags_valid=true;fake_wheels[i].flags_ms=clock_ms;fake_wheels[i].flags_sequence++;return PLATFORM_ERR_OK;}
platform_err_t bsp_imu_init(void){return PLATFORM_ERR_OK;}
platform_err_t bsp_imu_poll(void){return PLATFORM_ERR_OK;}
platform_err_t bsp_imu_get_state(bsp_imu_state_t *out){*out=(bsp_imu_state_t){0};return PLATFORM_ERR_OK;}
static void step(void){clock_ms+=20;chassis_step();}
static chassis_status_t current(void){chassis_status_t s;assert(chassis_get_status(&s)==0);return s;}
static void boot_ready(void){
 for(unsigned i=0;i<4;i++)fake_wheels[i]=(bsp_zdt_state_t){.address=(uint8_t)(i+1),.flags=ZDT_FLAG_ENABLE,.position_raw=-9007199254740993LL};
 assert(chassis_init()==0);step();step();step();assert(chassis_arm()==0);
 for(int i=0;i<30&&current().mode!=CHASSIS_READY;i++){step();}assert(current().mode==CHASSIS_READY);
}
static void move(void){assert(chassis_set_velocity(100,0,0)==0);step();assert(current().phase==CHASSIS_MOTION_VELOCITY);}
static void replay_log(unsigned row){
 const int64_t prev[6][4]={{90808,235720,208794,317267},{59694,216684,214676,330246},{56432,272548,259600,354441},{65533,277820,271484,361973},{52100,267614,262536,356224},{50814,259721,266101,356967}};
 const int64_t curr[6][4]={{93296,238132,211254,319684},{57371,214427,212234,327765},{58788,274819,262138,356919},{63176,275519,268956,359541},{54417,269853,264857,358600},{48500,257316,263765,354550}};
 const uint32_t times[6]={19260,35900,316820,381760,507020,524680},all_ages[6][4]={{18,17,17,16},{18,17,17,16},{18,17,16,16},{18,17,16,16},{18,17,17,16},{18,17,17,16}};
 const uint32_t now=times[row];const uint32_t *ages=all_ages[row];
 const bsp_imu_state_t imu={0};state.pose=(chassis_pose_t){0};state.odom_sequence=50;state.world_pose_set=true;
 for(unsigned i=0;i<4;i++){
  last_raw[i]=prev[row][i];last_position_ms[i]=now-ages[i]-4;
  wheels[i]=(bsp_zdt_state_t){.position_raw=curr[row][i],.position_valid=true,.position_ms=now-ages[i],.position_sequence=position_used[i]+1};
 }
 sample_ms=now-16-4;baseline=true;
 update_odometry(now,&imu);assert(state.odom_sequence==50&&baseline&&state.world_pose_set);
 for(unsigned i=0;i<4;i++){assert(last_raw[i]==prev[row][i]);assert(last_position_ms[i]==now-ages[i]-4);}
 /* Next feedback advances20ms; counts accumulate from the unchanged baseline. */
 float expected=0;
 for(unsigned i=0;i<4;i++){
  wheels[i].position_ms+=20;wheels[i].position_sequence++;
  wheels[i].position_raw+=curr[row][i]-prev[row][i];
  expected+=(float)(2*(curr[row][i]-prev[row][i]))*0.25f*3.14159265358979323846f*CHASSIS_WHEEL_DIAMETER_MM/CHASSIS_COUNTS_PER_WHEEL_REV;
 }
 update_odometry(now+20,&imu);assert(state.odom_sequence==51&&fabsf(state.pose.x_mm-expected)<0.01f);
 assert(fabsf(state.velocity.vx_mm_s-expected/0.024f)<0.1f);
 for(unsigned i=0;i<4;i++)assert(last_raw[i]==wheels[i].position_raw&&last_position_ms[i]==wheels[i].position_ms);
}
static void check_line_stop(float direction_x, float direction_y)
{
 chassis_tuning_t tuning = configured_tuning;
 tuning.position_tol = 3.0f;
 const chassis_pose_t start = {0};
 const chassis_velocity_t stopped = {0};
 const chassis_velocity_t moving = {20.0f * direction_x, 20.0f * direction_y, 0.0f};
 const mecanum_turn_goal_t no_turn = {0};
 mecanum_motion_t line;
 chassis_velocity_t cmd;
 const float dt = 0.02f;
 const float target = 100.0f;
 mecanum_start_line(&line, start, target * direction_x, target * direction_y, 0.0f, no_turn,
                    (unsigned)tuning.settle);

 /* Small perpendicular errors on both sides produce no correction during travel. */
 for (int sign = -1; sign <= 1; sign += 2) {
  const float offset = 0.8f * (float)sign;
  const chassis_pose_t noisy = {50.0f * direction_x - offset * direction_y,
                                50.0f * direction_y + offset * direction_x, 0.0f};
  assert(!mecanum_motion_step(&tuning, &line, noisy, moving, true, dt, &cmd));
  assert(fabsf(-cmd.vx_mm_s * direction_y + cmd.vy_mm_s * direction_x) < 0.001f);
 }
 const chassis_pose_t off_line = {50.0f * direction_x - 5.0f * direction_y,
                                  50.0f * direction_y + 5.0f * direction_x, 0.0f};
 assert(!mecanum_motion_step(&tuning, &line, off_line, moving, true, dt, &cmd));
 assert(-cmd.vx_mm_s * direction_y + cmd.vy_mm_s * direction_x < -0.1f);

 /* Approach at the terminal speed, then cross the braking threshold while stopping. */
 const chassis_pose_t approach = {96.0f * direction_x, 96.0f * direction_y, 0.0f};
 for (unsigned i = 0; i < 5; ++i) {
  assert(!mecanum_motion_step(&tuning, &line, approach, moving, true, dt, &cmd));
 }
 assert(fabsf(hypotf(cmd.vx_mm_s, cmd.vy_mm_s) - 20.0f) < 0.01f);
 const chassis_pose_t inside = {97.9f * direction_x, 97.9f * direction_y, 0.0f};
 const chassis_pose_t small_overshoot = {102.9f * direction_x, 102.9f * direction_y, 0.0f};
 assert(!mecanum_motion_step(&tuning, &line, inside, moving, true, dt, &cmd));
 for (unsigned i = 0; i < 4; ++i) {
  assert(!mecanum_motion_step(&tuning, &line, small_overshoot, moving, true, dt, &cmd));
  assert(cmd.vx_mm_s * direction_x + cmd.vy_mm_s * direction_y >= 0.0f);
 }
 assert(cmd.vx_mm_s == 0.0f && cmd.vy_mm_s == 0.0f);

 mecanum_motion_t large_drift = line;
 const chassis_pose_t outside = {106.0f * direction_x, 106.0f * direction_y, 0.0f};
 assert(!mecanum_motion_step(&tuning, &large_drift, outside, moving, true, dt, &cmd));
 assert(cmd.vx_mm_s == 0.0f && cmd.vy_mm_s == 0.0f);
 assert(!mecanum_motion_step(&tuning, &large_drift, outside, stopped, false, dt, &cmd));
 assert(cmd.vx_mm_s == 0.0f && cmd.vy_mm_s == 0.0f);
 assert(!mecanum_motion_step(&tuning, &large_drift, outside, stopped, true, dt, &cmd));
 assert(cmd.vx_mm_s * direction_x + cmd.vy_mm_s * direction_y < 0.0f);

 for (unsigned i = 1; i <= (unsigned)tuning.settle; ++i) {
  const chassis_pose_t pose = i % 2 == 0 ? inside : small_overshoot;
  const bool done = mecanum_motion_step(&tuning, &line, pose, stopped, true, dt, &cmd);
  assert(done == (i == (unsigned)tuning.settle));
  assert(cmd.vx_mm_s == 0.0f && cmd.vy_mm_s == 0.0f);
 }
}

static void check_fine_stop(chassis_pose_t pose)
{
 const chassis_tuning_t tuning = configured_tuning;
 const chassis_velocity_t stopped = {0};
 const float dt = CHASSIS_PERIOD_MS * 0.001f;
 const float wheel_mm_s_per_unit = 3.14159265358979323846f * CHASSIS_WHEEL_DIAMETER_MM / 600.0f;
 const mecanum_turn_goal_t no_turn = {0};
 mecanum_motion_t line;
 chassis_velocity_t command;
 mecanum_start_line(&line, (chassis_pose_t){-100.0f, 0.0f, 0.0f}, 0.0f, 0.0f, 0.0f, no_turn,
                    (unsigned)tuning.settle);

 chassis_velocity_t measured = stopped;
 for (unsigned i = 0; i < 100; ++i) {
  if (mecanum_motion_step(&tuning, &line, pose, measured, true, dt, &command)) {
   assert(hypotf(pose.x_mm, pose.y_mm) <= 0.1f);
   return;
  }
  int16_t wheel_speed_x10[MECANUM_WHEEL_COUNT];
  float wheel_mm_s[MECANUM_WHEEL_COUNT];
  mecanum_inverse(command, wheel_speed_x10);
  for (unsigned wheel = 0; wheel < MECANUM_WHEEL_COUNT; ++wheel) {
   wheel_mm_s[wheel] = wheel_speed_x10[wheel] * wheel_mm_s_per_unit;
  }
  const mecanum_delta_t speed = mecanum_forward(wheel_mm_s);
  measured = (chassis_velocity_t){speed.dx_mm, speed.dy_mm, speed.dyaw_deg};
  mecanum_integrate(&pose, (mecanum_delta_t){speed.dx_mm * dt, speed.dy_mm * dt, speed.dyaw_deg * dt});
 }
 assert(!"Fine motion did not settle");
}

int main(int argc,char **argv){
 assert(argc==2);boot_ready();unsigned queries=flags_queries;
 if(!strcmp(argv[1],"planned-heading")){
  assert(chassis_set_pose(0,0,5.0f)==PLATFORM_ERR_OK);step();
  for(int i=0;i<10&&!current().odom_valid;i++)step();
  assert(current().odom_valid&&current().world_pose_set);
  chassis_tuning_t updated_tuning = configured_tuning;
  updated_tuning.settle += 1.0f;
  assert(chassis_move_to(100,0)==PLATFORM_ERR_OK);
  assert(chassis_set_tuning(&updated_tuning)==PLATFORM_ERR_BUSY);
  const request_t request = take_request();
  assert(request.kind==LINE);
  assert(chassis_set_tuning(&updated_tuning)==PLATFORM_ERR_BUSY);
  apply_request(request,clock_ms);
  publish_state();
  step();
  assert(chassis_set_tuning(&updated_tuning)==PLATFORM_ERR_BUSY);
  assert(motion.target.yaw_deg==5.0f&&fabsf(velocity_command.wz_deg_s)<0.01f);
  assert(motion.required_settle_samples==(unsigned)configured_tuning.settle);
  assert(chassis_stop()==PLATFORM_ERR_OK);step();
  assert(chassis_set_tuning(&updated_tuning)==PLATFORM_ERR_OK);
  chassis_tuning_t readback;
  assert(chassis_get_tuning(&readback)==PLATFORM_ERR_OK&&readback.settle==updated_tuning.settle);

  assert(chassis_follow_segment(100,0,0,false,0)==PLATFORM_ERR_OK);step();
  assert(motion.target.yaw_deg==0.0f&&velocity_command.vx_mm_s>0.0f&&velocity_command.wz_deg_s<0.0f);
  mecanum_motion_t example=motion;
  chassis_velocity_t cmd;
  const chassis_velocity_t stopped={0};
  const chassis_pose_t aligned={100,0,0};
  for(unsigned i=0;i<4;++i){
   assert(!mecanum_motion_step(&configured_tuning,&example,aligned,stopped,false,0.02f,&cmd));
  }
  assert(cmd.vx_mm_s==0.0f&&cmd.vy_mm_s==0.0f);
  assert(mecanum_motion_step(&configured_tuning,&example,aligned,stopped,true,0.02f,&cmd));
  assert(chassis_stop()==PLATFORM_ERR_OK);step();

  assert(chassis_follow_segment(100,0,90.0f,true,360.0f)==PLATFORM_ERR_OK);step();
  assert(motion.phase==CHASSIS_MOTION_LINE&&motion.target.yaw_deg==90.0f&&motion.next_turn.enabled&&motion.next_turn.yaw_deg==360.0f);
  example=motion;
  assert(!mecanum_motion_step(&configured_tuning,&example,(chassis_pose_t){100,0,85.0f},stopped,true,0.02f,&cmd));
  assert(example.phase==CHASSIS_MOTION_LINE&&cmd.wz_deg_s>0.0f);
  assert(!mecanum_motion_step(&configured_tuning,&example,(chassis_pose_t){100,0,90.0f},stopped,true,0.02f,&cmd));
  assert(example.phase==CHASSIS_MOTION_LINE&&cmd.vx_mm_s==0.0f&&cmd.vy_mm_s==0.0f);
  assert(!mecanum_motion_step(&configured_tuning,&example,(chassis_pose_t){100,0,90.0f},stopped,true,0.02f,&cmd));
  assert(example.phase==CHASSIS_MOTION_TURN&&example.target.yaw_deg==0.0f&&cmd.wz_deg_s<0.0f);
  const chassis_pose_t turned={100,0,0.0f};
  const chassis_velocity_t still_turning={.wz_deg_s=configured_tuning.stop_angular+1.0f};
  assert(!mecanum_motion_step(&configured_tuning,&example,(chassis_pose_t){100,0,1.0f},stopped,true,0.02f,&cmd));
  assert(!mecanum_motion_step(&configured_tuning,&example,turned,still_turning,true,0.02f,&cmd));
  assert(!mecanum_motion_step(&configured_tuning,&example,turned,stopped,false,0.02f,&cmd));
  assert(mecanum_motion_step(&configured_tuning,&example,turned,stopped,true,0.02f,&cmd));
  assert(cmd.vx_mm_s==0.0f&&cmd.vy_mm_s==0.0f&&cmd.wz_deg_s==0.0f);

  assert(chassis_stop()==PLATFORM_ERR_OK);step();
  assert(chassis_turn_90(CHASSIS_LEFT)==PLATFORM_ERR_OK);step();
  assert(motion.phase==CHASSIS_MOTION_TURN&&motion.required_settle_samples==(unsigned)updated_tuning.settle);
 }else if(!strcmp(argv[1],"line-stop")){
  check_line_stop(1.0f, 0.0f);
  check_line_stop(0.0f, 1.0f);
  assert(configured_tuning.position_tol == 0.1f);
  assert(chassis_set_tuning(&configured_tuning) == PLATFORM_ERR_OK);
  chassis_tuning_t too_small = configured_tuning;
  too_small.position_tol = 0.09f;
  assert(chassis_set_tuning(&too_small) == PLATFORM_ERR_PARAM);
  check_fine_stop((chassis_pose_t){-0.11f, 0.0f, 0.0f});
  check_fine_stop((chassis_pose_t){0.0f, 0.11f, 0.0f});
  check_fine_stop((chassis_pose_t){0.08f, 0.08f, 0.0f});
 }else if(!strcmp(argv[1],"large-count")){
  move();fake_wheels[2].position_raw+=100000;step();
  chassis_status_t s=current();assert(s.mode==CHASSIS_READY&&s.last_error==0&&s.fault.sequence==0&&s.odom_valid);
  assert(last_raw[2]==-9007199254640993LL);
  fake_wheels[2].position_raw-=200000;step();s=current();assert(s.mode==CHASSIS_READY&&s.fault.sequence==0&&last_raw[2]==-9007199254840993LL);
  motion_error=PLATFORM_ERR_FAIL;step();s=current();assert(s.mode==CHASSIS_FAULT&&s.fault.sequence==1&&s.fault.source==CHASSIS_FAULT_MOTION_TX);
  assert(s.fault.error==PLATFORM_ERR_FAIL&&s.fault.slot==255&&s.fault.time_ms==clock_ms);
  chassis_fault_summary_t frozen=s.fault;shutdown_error=PLATFORM_ERR_TIMEOUT;step();step();s=current();assert(memcmp(&frozen,&s.fault,sizeof frozen)==0);
  assert(chassis_disarm()==0);step();s=current();assert(memcmp(&frozen,&s.fault,sizeof frozen)==0);
  shutdown_error=0;assert(chassis_disarm()==0);for(int i=0;i<5;i++)step();assert(chassis_arm()==0);for(int i=0;i<30&&current().mode!=CHASSIS_READY;i++)step();assert(current().mode==CHASSIS_READY);
  motion_error=0;move();motion_error=PLATFORM_ERR_FAIL;step();s=current();assert(s.fault.sequence==2&&s.fault.source==CHASSIS_FAULT_MOTION_TX&&s.fault.slot==255);
 }else if(!strcmp(argv[1],"log-forward")){replay_log(0);
 }else if(!strcmp(argv[1],"log-reverse")){replay_log(1);
 }else if(!strcmp(argv[1],"log-forward3")){replay_log(2);
 }else if(!strcmp(argv[1],"log-reverse4")){replay_log(3);
 }else if(!strcmp(argv[1],"log-forward5")){replay_log(4);
 }else if(!strcmp(argv[1],"log-reverse6")){replay_log(5);
 }else if(!strcmp(argv[1],"large-count-short-window")){
  move();const bsp_imu_state_t imu={0};
  const uint32_t t=sample_ms;
  for(unsigned i=0;i<4;i++){wheels[i].position_ms=last_position_ms[i]+4;wheels[i].position_sequence++;}
  wheels[2].position_raw+=100000;
  update_odometry(t+4,&imu);assert(last_raw[2]!=wheels[2].position_raw);
  for(unsigned i=0;i<4;i++){wheels[i].position_ms=last_position_ms[i]+20;wheels[i].position_sequence++;}
  update_odometry(t+20,&imu);assert(state.mode==CHASSIS_READY&&state.fault.sequence==0&&last_raw[2]==wheels[2].position_raw);
 }else if(!strcmp(argv[1],"large-count-per-wheel")){
  const bsp_imu_state_t imu={0};baseline=true;sample_ms=1010;state.odom_valid=true;
  for(unsigned i=0;i<4;i++){last_raw[i]=0;last_position_ms[i]=i?1010:1000;wheels[i].position_raw=i==2?13000:100;wheels[i].position_ms=i?1030:1040;wheels[i].position_valid=true;wheels[i].position_sequence=position_used[i]+1;}
  update_odometry(1040,&imu);assert(state.mode==CHASSIS_READY&&last_raw[2]==13000&&state.fault.sequence==0);
 }else if(!strcmp(argv[1],"wrap-zero")){
  const bsp_imu_state_t imu={0};baseline=true;sample_ms=UINT32_MAX-10;const uint32_t seq=state.odom_sequence;
  for(unsigned i=0;i<4;i++){last_raw[i]=0;last_position_ms[i]=sample_ms;wheels[i].position_raw=100;wheels[i].position_ms=sample_ms;wheels[i].position_sequence=position_used[i]+1;}
  update_odometry(sample_ms,&imu);assert(state.odom_sequence==seq);
  for(unsigned i=0;i<4;i++){wheels[i].position_ms=last_position_ms[i]+20;wheels[i].position_sequence++;}
  update_odometry(sample_ms+20,&imu);assert(state.odom_sequence==seq+1);
 }else if(!strcmp(argv[1],"no-group-timeout")){
  move();frozen_sequence_slot=2;for(int i=0;i<12;i++)step();assert(current().mode==CHASSIS_FAULT&&current().fault.source==CHASSIS_FAULT_MOTION_ODOM);
 }else if(!strcmp(argv[1],"idle-rx")){
  move();poll_error=PLATFORM_ERR_FAIL;chassis_receive_poll();step();assert(current().mode==CHASSIS_FAULT&&current().fault.source==CHASSIS_FAULT_CAN_POLL);
 }else if(!strcmp(argv[1],"stop-short-window")){
  move();
  const uint32_t sequence = current().action_sequence;
  assert(chassis_set_velocity(50,0,0)==PLATFORM_ERR_OK);
  assert(chassis_stop()==PLATFORM_ERR_OK);
  assert(chassis_set_velocity(50,0,0)==PLATFORM_ERR_BUSY);
  clock_ms+=4;
  for(unsigned i=0;i<4;i++){fake_wheels[i].position_ms=last_position_ms[i]+4;fake_wheels[i].position_sequence++;}
  chassis_step();assert(current().phase==CHASSIS_MOTION_IDLE&&current().mode==CHASSIS_READY&&last_group_zero);
  assert(current().action_sequence==sequence&&current().action==CHASSIS_ACTION_CANCELLED);
 }else if(!strcmp(argv[1],"tx")){
  move();motion_error=PLATFORM_ERR_FAIL;step();
  chassis_status_t s=current();assert(s.fault.source==CHASSIS_FAULT_MOTION_TX&&s.fault.slot==255&&s.fault.error==PLATFORM_ERR_FAIL);
 }else if(!strcmp(argv[1],"query")){
  move();query_error_slot=1;step();
  assert(current().mode==CHASSIS_READY&&current().phase==CHASSIS_MOTION_VELOCITY);
  assert(current().fault.sequence==0&&!current().shutdown_pending);
  query_error_slot=-1;step();assert(current().odom_valid&&current().fault.sequence==0);
  query_error_slot=1;
  for(unsigned i=0;i<12&&current().mode==CHASSIS_READY;i++)step();
  assert(current().fault.source==CHASSIS_FAULT_POSITION_TIMEOUT&&current().fault.slot==1);
 }else if(!strcmp(argv[1],"rx-retry")){
  move();poll_error=PLATFORM_ERR_BUSY;chassis_receive_poll();step();
  assert(current().mode==CHASSIS_READY&&current().phase==CHASSIS_MOTION_VELOCITY);
  assert(current().fault.sequence==0&&recovery_attempts==0);
 }else if(!strcmp(argv[1],"can-recovery")){
  move();assert(chassis_set_velocity(150,0,0)==PLATFORM_ERR_OK);
  const unsigned sent=group_sends;
  poll_error=PLATFORM_ERR_FAIL;
  chassis_receive_poll();step();step();
  assert(current().mode==CHASSIS_FAULT&&current().shutdown_pending&&recovery_attempts==1);
  poll_error=PLATFORM_ERR_OK;
  for(unsigned i=0;i<9;i++)step();
  assert(recovery_attempts==2&&group_sends==sent);
  assert(current().mode==CHASSIS_FAULT&&!current().shutdown_pending&&current().odom_valid);
  assert(current().phase==CHASSIS_MOTION_IDLE&&current().fault.source==CHASSIS_FAULT_CAN_POLL);
  assert(chassis_set_velocity(150,0,0)==PLATFORM_ERR_BUSY);
 }else if(!strcmp(argv[1],"timeout")){
  stale_slot=2;for(int i=0;i<12;i++)step();assert(current().fault.source==CHASSIS_FAULT_POSITION_TIMEOUT&&current().fault.slot==2);
 }else if(!strcmp(argv[1],"poll")){
  poll_error=PLATFORM_ERR_FAIL;step();assert(current().fault.source==CHASSIS_FAULT_CAN_POLL&&current().fault.slot==255);
 }else if(!strcmp(argv[1],"motor")){
  fake_wheels[1].faults=2;step();assert(current().fault.source==CHASSIS_FAULT_MOTOR_REPORT&&current().fault.slot==1);
 }else if(!strcmp(argv[1],"arm-motor")){
  assert(chassis_disarm()==PLATFORM_ERR_OK);step();
  assert(chassis_arm()==PLATFORM_ERR_OK);
  for(int i=0;i<30&&!(current().arm_confirmed_mask&1U);++i)step();
  assert(current().mode==CHASSIS_ARMING&&(current().arm_confirmed_mask&1U));
  /* The final all-wheel check must catch a new fault on an already confirmed wheel. */
  fake_wheels[0].faults=2;
  for(int i=0;i<30&&current().mode==CHASSIS_ARMING;++i)step();
  const chassis_status_t s=current();
  assert(s.mode==CHASSIS_FAULT&&s.fault.source==CHASSIS_FAULT_MOTOR_REPORT);
  assert(s.fault.slot==0&&s.arm_failed_slot==0);
 }else if(!strcmp(argv[1],"stop")){
  move();motion_error=PLATFORM_ERR_FAIL;assert(chassis_stop()==0);step();assert(current().fault.source==CHASSIS_FAULT_STOP_TX);
 }else return 3;
 assert(flags_queries==queries||!strcmp(argv[1],"large-count")||!strcmp(argv[1],"arm-motor"));printf("PASS actual chassis: %s; count guard removed, timeout/stop/diagnostics retained\n",argv[1]);return 0;
}
