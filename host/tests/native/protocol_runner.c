/* Test harness for actual chassis_host parser/service. ! lines are harness-only, not device protocol. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
#include "stubs.h"
#include "navigation_service.h"
#include "chassis_host.c"
extern int32_t test_r_counts, test_r_target;
extern int16_t test_r_speed;
extern unsigned test_r_mode, test_r_kp, test_r_kd, test_r_fault, test_r_bad_crc, test_r_timeout;
extern bool test_r_follow;
int main(void){
#ifdef _WIN32
    _setmode(_fileno(stdout),_O_BINARY);
#endif
    if(nav_service_init()!=0||aux_motor_init()!=0)return 2;
    aux_motor_process(test_now);
    greeted=false;heartbeat_seen=false;
    char line[2048];
    while(fgets(line,sizeof line,stdin)){
        if(strncmp(line,"!fault ",7)==0){
            unsigned source=(unsigned)atoi(line+7);uint32_t seq=test_fault.sequence+1;
            test_fault=(chassis_fault_summary_t){
                .sequence=seq,.time_ms=test_now,.source=(chassis_fault_source_t)source,
                .error=PLATFORM_ERR_FAIL,.slot=source==6?2:255
            };
            test_mode=CHASSIS_FAULT;puts("!OK");fflush(stdout);continue;
        }
        if(strncmp(line,"!drive-init",11)==0){test_drive_begin();puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!drive-done",11)==0){test_drive_finish();puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!yaw ",5)==0){
            test_drive_set_yaw(strtof(line+5,NULL));puts("!OK");fflush(stdout);continue;
        }
        if(strncmp(line,"!drive",6)==0){
            if(test_drive_queued)printf("!DRIVE %.3f %.3f %.3f %u %.3f\n",(double)test_drive_target.x_mm,(double)test_drive_target.y_mm,(double)test_drive_target.yaw_deg,(unsigned)test_drive_turn,(double)test_drive_travel_yaw);
            else puts("!DRIVE IDLE");
            fflush(stdout);continue;
        }
        if(strncmp(line,"!tick ",6)==0){test_now+=(uint32_t)strtoul(line+6,NULL,10);check_heartbeat();nav_service_process(test_now);aux_motor_process(test_now);m8010_diag_step();rotation_log_step(false);puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!mode ",6)==0){test_mode=(chassis_mode_t)atoi(line+6);puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!step",5)==0){for(int i=0;i<12;i++){test_now+=10;nav_service_process(test_now);aux_motor_process(test_now);}puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!auxpos ",8)==0){unsigned addr;long long value;if(sscanf(line+8,"%u %lld",&addr,&value)==2&&addr>=5&&addr<=6){test_aux[addr-5].position_raw=value;test_aux[addr-5].position_valid=true;test_aux[addr-5].position_ms=test_now;test_aux[addr-5].position_sequence++;aux_motor_process(test_now);}puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!auxflags ",10)==0){unsigned addr,value;if(sscanf(line+10,"%u %u",&addr,&value)==2&&addr>=5&&addr<=6)test_aux[addr-5].flags=(uint8_t)value;puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!auxcounts",10)==0){printf("!AUX %u %u %u %u\n",test_aux_flags_queries[0],test_aux_flags_queries[1],test_aux_sends[0],test_aux_sends[1]);fflush(stdout);continue;}
        if(strncmp(line,"!motion",7)==0){printf("!MOTION %u\n",test_motion_calls);fflush(stdout);continue;}
        if(strncmp(line,"!rstate",7)==0){printf("!R %u %ld %ld %u %u\n",test_r_mode,(long)test_r_counts,(long)test_r_target,test_r_kp,test_r_kd);fflush(stdout);continue;}
        if(strncmp(line,"!rfollow ",9)==0){test_r_follow=atoi(line+9)!=0;puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!rspeed ",8)==0){test_r_speed=(int16_t)atoi(line+8);puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!rfault ",8)==0){test_r_fault=(unsigned)atoi(line+8);puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!rcrc ",6)==0){test_r_bad_crc=(unsigned)atoi(line+6);puts("!OK");fflush(stdout);continue;}
        if(strncmp(line,"!rtimeout ",10)==0){test_r_timeout=(unsigned)atoi(line+10);puts("!OK");fflush(stdout);continue;}
        if (strcmp(line, "!rlog\n") == 0) {
            rotation_log_step(true);
            puts("!OK"); fflush(stdout); continue;
        }
        if (strncmp(line, "!rmiss", 6) == 0) {
            test_r_timeout = 1U;
            test_now += 10U;
            m8010_diag_step();
            test_r_timeout = 0U;
            test_now += 10U;
            m8010_diag_step();
            puts("!OK"); fflush(stdout); continue;
        }
        if (strncmp(line, "!radvance", 9) == 0) {
            /* 模拟保持主机心跳且电机继续回复的 5.6 秒。 */
            for (unsigned i = 0; i < 560U; ++i) {
                test_now += 10U;
                heartbeat_ms = test_now;
                m8010_diag_step();
            }
            puts("!OK"); fflush(stdout); continue;
        }
        for(size_t i=0;line[i];i++)receive_byte((uint8_t)line[i]);
        test_now++;nav_service_process(test_now);aux_motor_process(test_now);m8010_diag_step();rotation_log_step(false);
    }
    return 0;
}
