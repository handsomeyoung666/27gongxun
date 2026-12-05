/* Minimal fake HAL for testing actual can_port.c, never part of firmware. */
#ifndef TEST_CAN_HAL_H
#define TEST_CAN_HAL_H
#include <stdint.h>
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct {uint32_t ESR,TSR;} CAN_TypeDef;
typedef struct {CAN_TypeDef *Instance;} CAN_HandleTypeDef;
typedef struct {uint32_t FilterBank,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterFIFOAssignment,FilterActivation;} CAN_FilterTypeDef;
typedef struct {uint32_t IDE,RTR,ExtId,StdId,DLC,TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef CAN_TxHeaderTypeDef CAN_RxHeaderTypeDef;
extern CAN_HandleTypeDef hcan1;
#define ENABLE 1U
#define DISABLE 0U
#define RESET 0U
#define CAN_ESR_BOFF 4U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_FILTER_FIFO0 0U
#define CAN_RX_FIFO0 0U
#define CAN_ID_STD 0U
#define CAN_ID_EXT 1U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 1U
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U
#define CAN_TSR_RQCP0 1U
#define CAN_TSR_TXOK0 2U
#define CAN_TSR_ALST0 4U
#define CAN_TSR_TERR0 8U
#define CAN_FLAG_RQCP0 1U
#define CAN_FLAG_RQCP1 256U
#define CAN_FLAG_RQCP2 65536U
#define CAN_FLAG_FOV0 0x10000000U
uint32_t test_get_flag(uint32_t flag);
void test_clear_flag(uint32_t flag);
void test_reset_can(void);
#define __HAL_RCC_CAN1_FORCE_RESET() test_reset_can()
#define __HAL_RCC_CAN1_RELEASE_RESET() ((void)0)
#define __HAL_CAN_GET_FLAG(h,f) ((void)(h),test_get_flag(f))
#define __HAL_CAN_CLEAR_FLAG(h,f) ((void)(h),test_clear_flag(f))
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __DMB(void){}
static inline void __set_PRIMASK(uint32_t x){(void)x;}
uint32_t HAL_GetTick(void);
uint32_t HAL_CAN_GetError(CAN_HandleTypeDef *h);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h,uint32_t mask);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h,uint32_t fifo);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h,CAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h,uint32_t mask);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h,uint32_t fifo,CAN_RxHeaderTypeDef *r,uint8_t *data);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h,CAN_TxHeaderTypeDef *r,uint8_t *data,uint32_t *mailbox);
#endif
