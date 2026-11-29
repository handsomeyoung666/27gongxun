#include "aux_motor_service.h"
#include "board_zdt_config.h"
#include "cmsis_os2.h"
#include <stddef.h>
#include <string.h>

typedef struct {
    aux_status_t status;aux_request_t request;
    bool pending,processing,observed_motion,monitoring,refresh;
    uint32_t speed_ms,command_ms,flags_base,flags_request_ms,retry_after;
    int64_t position_base;
} axis_t;
static axis_t axes[2];
static osMutexId_t mutex;
static const uint32_t slots[2]={CFG_ZDT_X_SLOT,CFG_ZDT_Z_SLOT};
static const uint8_t addresses[2]={CFG_ZDT_SLOT4_ADDR,CFG_ZDT_SLOT5_ADDR};
static uint32_t poll_ms;static unsigned poll_index;
static bool lock(void){return mutex!=NULL&&osMutexAcquire(mutex,osWaitForever)==osOK;}
static void unlock(void){(void)osMutexRelease(mutex);}
static int index_of(uint8_t address){for(int i=0;i<2;i++)if(addresses[i]==address)return i;return -1;}
static bool fresh(const bsp_zdt_state_t *s,uint32_t now){return s->position_valid&&now-s->position_ms<AUX_FEEDBACK_MS;}
static bool ready(const bsp_zdt_state_t *s,uint32_t now){return fresh(s,now)&&(s->flags&ZDT_FLAG_ENABLE)&&!s->faults&&!(s->flags&(ZDT_FLAG_STALL|ZDT_FLAG_PROTECT));}
static bool moving(aux_phase_t phase){return phase==AUX_SPEED_SENT||phase==AUX_POSITION_SENT;}
static void queue(axis_t *a,aux_request_t r,platform_err_t error){
    a->request=r;a->pending=true;a->retry_after=0;a->status.sequence++;a->status.op=r.op;a->status.phase=AUX_QUEUED;a->status.error=error;
}
platform_err_t aux_motor_init(void){
    if(mutex)return PLATFORM_ERR_ALREADY_INIT;
    const osMutexAttr_t attr={.name="aux_motor",.attr_bits=osMutexPrioInherit};mutex=osMutexNew(&attr);
    if(!mutex)return PLATFORM_ERR_NO_MEMORY;
    for(int i=0;i<2;i++){
        axes[i].status.address=addresses[i];queue(&axes[i],(aux_request_t){.op=AUX_STOP},PLATFORM_ERR_OK);
    }
    return PLATFORM_ERR_OK;
}
platform_err_t aux_motor_get(uint8_t address,aux_status_t *out){
    const int i=index_of(address);if(i<0||!out)return PLATFORM_ERR_PARAM;
    if(!lock())return PLATFORM_ERR_NOT_INITIALIZED;
    *out=axes[i].status;unlock();return PLATFORM_ERR_OK;
}
platform_err_t aux_motor_submit(uint8_t address,aux_request_t r,uint32_t now,uint32_t *sequence){
    const int i=index_of(address);
    if(i<0||!sequence||r.op<AUX_ENABLE||r.op>AUX_POSITION)return PLATFORM_ERR_PARAM;
    if(r.op==AUX_SPEED&&(r.value<-(int32_t)ZDT_RPM_X10_MAX||r.value>(int32_t)ZDT_RPM_X10_MAX))return PLATFORM_ERR_PARAM;
    if(r.op==AUX_POSITION&&(r.mode>ZDT_POS_REL_NOW||r.value< -AUX_PULSE_LIMIT||r.value>AUX_PULSE_LIMIT||r.speed<1U||r.speed>ZDT_RPM_X10_MAX))return PLATFORM_ERR_PARAM;
    if(!lock())return PLATFORM_ERR_NOT_INITIALIZED;
    axis_t *a=&axes[i];platform_err_t result=PLATFORM_ERR_OK;
    if(r.op==AUX_STOP&&a->status.op==AUX_DISABLE&&(a->pending||a->processing||a->status.phase==AUX_CONFIRM)){}
    else if(r.op==AUX_STOP||r.op==AUX_DISABLE){queue(a,r,PLATFORM_ERR_OK);}
    else if(a->pending||a->processing||a->status.phase==AUX_CONFIRM){result=PLATFORM_ERR_BUSY;}
    else if(r.op==AUX_ENABLE&&a->monitoring){result=PLATFORM_ERR_BUSY;}
    else if(r.op==AUX_SPEED&&a->status.phase==AUX_SPEED_SENT&&a->request.value==r.value&&a->request.accel==r.accel){a->speed_ms=now;}
    else if((r.op==AUX_SPEED||r.op==AUX_POSITION)&&(!a->status.enable_confirmed||!ready(&a->status.feedback,now)||moving(a->status.phase))){result=PLATFORM_ERR_BUSY;}
    else {queue(a,r,PLATFORM_ERR_OK);if(r.op==AUX_SPEED)a->speed_ms=now;}
    *sequence=a->status.sequence;unlock();return result;
}
void aux_motor_stop_all(void){
    if(!lock())return;
    for(int i=0;i<2;i++){
        axis_t *a=&axes[i];
        if(a->status.op==AUX_DISABLE&&(a->pending||a->processing||a->status.phase==AUX_CONFIRM))continue;
        queue(a,(aux_request_t){.op=AUX_STOP},PLATFORM_ERR_OK);
    }
    unlock();
}
bool aux_motor_is_moving(void){
    if(!lock())return false;
    bool active=false;for(int i=0;i<2;i++)if(moving(axes[i].status.phase)||(axes[i].pending&&(axes[i].request.op==AUX_SPEED||axes[i].request.op==AUX_POSITION)))active=true;
    unlock();return active;
}
platform_err_t aux_motor_refresh(uint8_t address){
    const int i=index_of(address);if(i<0)return PLATFORM_ERR_PARAM;
    if(!lock())return PLATFORM_ERR_NOT_INITIALIZED;
    axes[i].refresh=true;unlock();return PLATFORM_ERR_OK;
}

void aux_motor_process(uint32_t now){
    for(int i=0;i<2;i++){
        bsp_zdt_state_t feedback={0};const platform_err_t read=bsp_zdt_get_state(slots[i],&feedback);
        if(!lock())return;
        axis_t *a=&axes[i];if(read==PLATFORM_ERR_OK){a->status.feedback=feedback;if(feedback.flags_valid&&(!(feedback.flags&ZDT_FLAG_ENABLE)||feedback.faults))a->status.enable_confirmed=false;}
        if(read==PLATFORM_ERR_NOT_INITIALIZED){unlock();continue;}
        if(!a->pending&&!a->processing&&a->monitoring){
            const bool expired=a->status.phase==AUX_SPEED_SENT&&now-a->speed_ms>=AUX_SPEED_LEASE_MS;
            if(expired||read!=PLATFORM_ERR_OK||!a->status.enable_confirmed||!ready(&feedback,now))queue(a,(aux_request_t){.op=AUX_STOP},expired||!fresh(&feedback,now)?PLATFORM_ERR_TIMEOUT:PLATFORM_ERR_FAIL);
        }
        if(a->status.phase==AUX_CONFIRM&&!a->pending){
            const bool enabled=a->status.op==AUX_ENABLE;
            if(feedback.flags_valid&&feedback.flags_sequence!=a->flags_base&&now-feedback.flags_ms<AUX_FEEDBACK_MS&&!!(feedback.flags&ZDT_FLAG_ENABLE)==enabled){
                const bool fault=enabled&&(feedback.faults||(feedback.flags&(ZDT_FLAG_STALL|ZDT_FLAG_PROTECT)));
                a->status.phase=fault?AUX_ERROR:AUX_IDLE;a->status.error=fault?PLATFORM_ERR_FAIL:PLATFORM_ERR_OK;a->status.enable_confirmed=enabled&&!fault;
            }
            else if(now-a->command_ms>=AUX_CONFIRM_MS){a->status.phase=AUX_ERROR;a->status.error=PLATFORM_ERR_TIMEOUT;}
        }
        if(a->status.phase==AUX_POSITION_SENT&&read==PLATFORM_ERR_OK){
            if(feedback.position_raw!=a->position_base||(feedback.flags_valid&&feedback.flags_sequence!=a->flags_base&&!(feedback.flags&ZDT_FLAG_REACHED)))a->observed_motion=true;
            if(a->observed_motion&&fresh(&feedback,now)&&feedback.flags_sequence!=a->flags_base&&(feedback.flags&ZDT_FLAG_REACHED))a->status.phase=AUX_POSITION_DONE;
        }
        const bool pending=a->pending&&(!a->retry_after||(int32_t)(now-a->retry_after)>=0);
        const aux_request_t request=a->request;const uint32_t sequence=a->status.sequence,speed_ms=a->speed_ms;
        const platform_err_t reason=a->status.error;
        const bool refresh=a->refresh;a->refresh=false;
        const bool confirm=a->status.phase==AUX_CONFIRM&&now-a->flags_request_ms>=100U;
        if(confirm||refresh)a->flags_request_ms=now;
        if(pending){a->pending=false;a->processing=true;a->flags_base=feedback.flags_sequence;a->position_base=feedback.position_raw;a->observed_motion=false;}
        unlock();
        if(refresh||confirm)(void)bsp_zdt_request_flags(slots[i]);
        if(!pending)continue;
        platform_err_t result=PLATFORM_ERR_OK;
        if((request.op==AUX_SPEED||request.op==AUX_POSITION)&&(!ready(&feedback,now)||(request.op==AUX_SPEED&&now-speed_ms>=AUX_SPEED_LEASE_MS)))result=PLATFORM_ERR_BUSY;
        else switch(request.op){
            case AUX_ENABLE:result=bsp_zdt_enable(slots[i]);break;
            case AUX_DISABLE:result=bsp_zdt_disable(slots[i]);break;
            case AUX_STOP:result=bsp_zdt_stop(slots[i]);break;
            case AUX_SPEED:result=bsp_zdt_set_speed_x10(slots[i],(int16_t)request.value,request.accel);break;
            case AUX_POSITION:result=bsp_zdt_run_position(slots[i],(zdt_pos_mode_t)request.mode,request.value,request.speed,request.accel);break;
        }
        if(!lock())return;
        a=&axes[i];a->processing=false;
        if(a->status.sequence==sequence){
            if(result==PLATFORM_ERR_OK){if(request.op==AUX_SPEED||request.op==AUX_POSITION)a->monitoring=true;else if(request.op==AUX_STOP||request.op==AUX_DISABLE)a->monitoring=false;}
            a->command_ms=now;a->status.error=result!=PLATFORM_ERR_OK?result:(request.op==AUX_DISABLE?PLATFORM_ERR_OK:reason);
            if(a->status.error!=PLATFORM_ERR_OK)a->status.phase=AUX_ERROR;
            else if(request.op==AUX_ENABLE||request.op==AUX_DISABLE){a->status.phase=AUX_CONFIRM;a->flags_request_ms=now-100U;}
            else if(request.op==AUX_SPEED)a->status.phase=AUX_SPEED_SENT;
            else if(request.op==AUX_POSITION)a->status.phase=AUX_POSITION_SENT;
            else a->status.phase=AUX_STOP_SENT;
            if(result!=PLATFORM_ERR_OK&&(request.op==AUX_STOP||request.op==AUX_DISABLE)){a->pending=true;a->retry_after=now+100U;}
            if(result!=PLATFORM_ERR_OK&&(request.op==AUX_SPEED||request.op==AUX_POSITION)){
                a->request=(aux_request_t){.op=AUX_STOP};a->status.op=AUX_STOP;a->pending=true;a->retry_after=0;a->monitoring=true;
            }
        }
        unlock();
    }
    /* 与底盘一致：正常阶段不主动读取0x3A，仅保持位置反馈 */
    if(now-poll_ms>=100U){poll_ms=now;const unsigned i=poll_index%2U;
        (void)bsp_zdt_request_position(slots[i]);poll_index=(poll_index+1U)%2U;}
}
