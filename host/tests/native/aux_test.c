#include "aux_motor_service.h"
#include "stubs.h"
#include <assert.h>
#include <stdio.h>
static aux_status_t state(unsigned address){aux_status_t s;assert(aux_motor_get((uint8_t)address,&s)==0);return s;}
static void tick(unsigned duration){for(unsigned i=0;i<duration;i+=20){test_now+=20;aux_motor_process(test_now);}}
int main(void){
 assert(aux_motor_init()==0);aux_motor_process(test_now);tick(300);
 assert(test_aux_last_op[0]==3&&test_aux_last_op[1]==3);
 assert(test_aux_flags_queries[0]==0&&test_aux_flags_queries[1]==0);
 uint32_t seq;unsigned sends=test_aux_sends[0];
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_ENABLE},test_now,&seq)==0);assert(test_aux_sends[0]==sends);
 tick(100);assert(state(5).enable_confirmed);assert(!state(6).enable_confirmed);
 const unsigned queries=test_aux_flags_queries[0];tick(1200);assert(test_aux_flags_queries[0]==queries);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=100},test_now,&seq)==0);tick(20);assert(test_aux_last_op[0]==4);
 for(int i=0;i<15;i++){assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=100},test_now,&seq)==0);tick(120);}
 assert(state(5).phase==AUX_SPEED_SENT);assert(state(5).enable_confirmed);assert(test_aux_flags_queries[0]==queries);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_ENABLE},test_now,&seq)==PLATFORM_ERR_BUSY);
 tick(320);assert(test_aux_last_op[0]==3);assert(state(5).phase==AUX_ERROR&&state(5).error==PLATFORM_ERR_TIMEOUT);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_POSITION,.value=-100,.speed=100,.mode=2},test_now,&seq)==0);tick(20);assert(aux_motor_is_moving());
 test_aux[0].position_raw=123;tick(220);assert(state(5).phase==AUX_POSITION_SENT);assert(test_aux_flags_queries[0]==queries);
 test_aux[0].flags|=ZDT_FLAG_REACHED;assert(aux_motor_refresh(5)==0);tick(40);assert(state(5).phase==AUX_POSITION_DONE);assert(test_aux_flags_queries[0]==queries+1);
 tick(1000);assert(test_aux_flags_queries[0]==queries+1);assert(!aux_motor_is_moving());
 test_aux_no_position=true;tick(600);assert(test_aux_last_op[0]==3&&state(5).error==PLATFORM_ERR_TIMEOUT);test_aux_no_position=false;tick(220);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=100},test_now,&seq)==0);aux_motor_stop_all();tick(20);assert(test_aux_last_op[0]==3&&!aux_motor_is_moving());
 test_aux_fail_stop[0]=2;assert(aux_motor_submit(5,(aux_request_t){.op=AUX_STOP},test_now,&seq)==0);tick(20);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=100},test_now,&seq)==PLATFORM_ERR_BUSY);tick(220);assert(state(5).phase==AUX_ERROR);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=100},test_now,&seq)==0);tick(20);assert(state(5).phase==AUX_SPEED_SENT);aux_motor_stop_all();tick(20);
 test_aux_fail_disable[0]=2;assert(aux_motor_submit(5,(aux_request_t){.op=AUX_DISABLE},test_now,&seq)==0);tick(20);aux_motor_stop_all();
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_STOP},test_now,&seq)==0);assert(state(5).op==AUX_DISABLE);tick(320);assert(state(5).phase==AUX_IDLE&&!state(5).enable_confirmed);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_ENABLE},test_now,&seq)==0);tick(100);assert(state(5).enable_confirmed);
 test_aux_no_flags=true;assert(aux_motor_submit(5,(aux_request_t){.op=AUX_DISABLE},test_now,&seq)==0);tick(1040);assert(state(5).phase==AUX_ERROR&&state(5).error==PLATFORM_ERR_TIMEOUT);test_aux_no_flags=false;
 assert(aux_motor_submit(1,(aux_request_t){.op=AUX_ENABLE},test_now,&seq)==PLATFORM_ERR_PARAM);
 assert(aux_motor_submit(5,(aux_request_t){.op=AUX_SPEED,.value=3001},test_now,&seq)==PLATFORM_ERR_PARAM);
 assert(aux_motor_submit(6,(aux_request_t){.op=AUX_POSITION,.value=100,.speed=0,.mode=2},test_now,&seq)==PLATFORM_ERR_PARAM);
 assert(aux_motor_submit(6,(aux_request_t){.op=AUX_POSITION,.value=100,.speed=100,.mode=3},test_now,&seq)==PLATFORM_ERR_PARAM);
 puts("PASS 05/06 service: queued CAN ownership, independent enable confirmation, no steady 0x3A polling, manual refresh, long speed hold with cached enable, speed lease/feedback timeout, position confirmation, priority stop/disable, failed stop/disable retry, invalid inputs.");return 0;
}
