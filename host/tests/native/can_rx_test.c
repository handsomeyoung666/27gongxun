#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include "can_port.c"
static CAN_TypeDef registers;
CAN_HandleTypeDef hcan1={.Instance=&registers};
static uint32_t time_ms,complete_at;
static unsigned fifo_size,arrivals,delivered,lost;
static bool active,never_complete,overflow_flag;
static unsigned reset_count;
static bool stuck_mailbox,rx_error,init_error;
void test_reset_can(void){
 registers=(CAN_TypeDef){0};fifo_size=0;active=false;stuck_mailbox=false;reset_count++;
}
uint32_t test_get_flag(uint32_t f){return f==CAN_FLAG_FOV0&&overflow_flag;}
void test_clear_flag(uint32_t f){if(f==CAN_FLAG_FOV0)overflow_flag=false;else registers.TSR&=~(f*15U);}
uint32_t HAL_GetTick(void){
 ++time_ms;
 if(active){arrivals++;if(fifo_size<3)fifo_size++;else{lost++;overflow_flag=true;}if(!never_complete&&time_ms>=complete_at)registers.TSR=CAN_TSR_RQCP0|CAN_TSR_TXOK0;}
 return time_ms;
}
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h){(void)h;return 0;}
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h,uint32_t m){(void)h;(void)m;return stuck_mailbox;}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t f){(void)h;(void)f;return fifo_size;}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h){(void)h;return 1;}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f){(void)h;(void)f;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h){(void)h;return init_error?HAL_ERROR:HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h){(void)h;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t m){(void)h;(void)m;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t f,CAN_RxHeaderTypeDef *r,uint8_t *data){(void)h;(void)f;assert(fifo_size);if(rx_error)return HAL_ERROR;fifo_size--;*r=(CAN_RxHeaderTypeDef){.IDE=CAN_ID_EXT,.ExtId=0x100,.DLC=3};data[0]=0x3a;data[1]=3;data[2]=0x6b;return HAL_OK;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *r,uint8_t *d,uint32_t *m){(void)h;(void)r;(void)d;*m=CAN_TX_MAILBOX0;complete_at=time_ms+4;active=true;return HAL_OK;}
static void received(const core_can_frame_t *f,void *ctx){(void)ctx;assert(f->id==0x100&&f->data[0]==0x3a);delivered++;assert(core_can_send(EN_CORE_CAN_ZDT,f,20)==PLATFORM_ERR_BUSY);}
int main(void){
 assert(core_can_reg_rx(EN_CORE_CAN_ZDT,received,NULL)==0);assert(core_can_start(EN_CORE_CAN_ZDT)==0);
 const core_can_frame_t command={.id=0x100,.extended=1,.dlc=3,.data={0xf6,0,0x6b}};
 assert(core_can_send(EN_CORE_CAN_ZDT,&command,20)==0);active=false;assert(delivered>=4&&arrivals==delivered&&lost==0);
 never_complete=true;assert(core_can_send(EN_CORE_CAN_ZDT,&command,20)==PLATFORM_ERR_TIMEOUT);active=false;assert(core_can_poll(EN_CORE_CAN_ZDT)==0);assert(lost==0&&arrivals==delivered);
 core_can_diag_t d;assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0);assert(d.tx_ok_count==1&&d.tx_timeout_count==1&&d.rx_count==delivered&&d.rx_overrun_count==0);
 overflow_flag=true;assert(core_can_poll(EN_CORE_CAN_ZDT)==0);assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0&&d.rx_overrun_count==1);

 fifo_size=1;rx_error=true;
 assert(core_can_poll(EN_CORE_CAN_ZDT)==PLATFORM_ERR_BUSY);
 rx_error=false;assert(core_can_poll(EN_CORE_CAN_ZDT)==PLATFORM_ERR_OK&&fifo_size==0);
 assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0&&d.rx_error_count==1);

 registers.ESR=CAN_ESR_BOFF;
 assert(core_can_poll(EN_CORE_CAN_ZDT)==PLATFORM_ERR_FAIL);
 assert(core_can_recover(EN_CORE_CAN_ZDT)==PLATFORM_ERR_BUSY&&reset_count==0);
 registers.ESR=0;fifo_size=1;
 const unsigned before_recovery=delivered;
 assert(core_can_recover(EN_CORE_CAN_ZDT)==PLATFORM_ERR_OK&&reset_count==0);
 assert(fifo_size==0&&delivered==before_recovery);

 stuck_mailbox=true;
 assert(core_can_send(EN_CORE_CAN_ZDT,&command,20)==PLATFORM_ERR_TIMEOUT);
 active=false;
 assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0&&d.faulted&&d.abort_timeout_count==1);
 assert(core_can_poll(EN_CORE_CAN_ZDT)==PLATFORM_ERR_FAIL);
 init_error=true;assert(core_can_recover(EN_CORE_CAN_ZDT)==PLATFORM_ERR_FAIL);
 assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0&&d.faulted&&!d.started);
 init_error=false;assert(core_can_recover(EN_CORE_CAN_ZDT)==PLATFORM_ERR_OK&&reset_count==2);
 assert(core_can_get_diag(EN_CORE_CAN_ZDT,&d)==0&&!d.faulted&&d.started&&d.abort_timeout_count==1);
 const unsigned before=delivered;
 never_complete=false;
 assert(core_can_send(EN_CORE_CAN_ZDT,&command,20)==PLATFORM_ERR_OK&&delivered>before);
 puts("PASS CAN RX retry, Bus-Off and latched abort recovery; RX callback retained.");return 0;
}
