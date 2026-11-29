/** @file @brief 05/06 独立调试 服务请求可跨任务 BSP调用仅在底盘任务执行 */
#ifndef GX_AUX_MOTOR_SERVICE_H
#define GX_AUX_MOTOR_SERVICE_H
#include "zdt_motor_adaption.h"
#define AUX_FEEDBACK_MS 500U
#define AUX_SPEED_LEASE_MS 300U
#define AUX_CONFIRM_MS 1000U
#define AUX_PULSE_LIMIT 999999999L
typedef enum { AUX_ENABLE=1,AUX_DISABLE,AUX_STOP,AUX_SPEED,AUX_POSITION } aux_op_t;
typedef enum { AUX_IDLE,AUX_QUEUED,AUX_CONFIRM,AUX_SPEED_SENT,AUX_POSITION_SENT,AUX_STOP_SENT,AUX_ERROR,AUX_POSITION_DONE } aux_phase_t;
typedef struct { aux_op_t op;int32_t value;uint16_t speed;uint8_t mode,accel; } aux_request_t;
typedef struct {
    uint8_t address;uint32_t sequence;aux_phase_t phase;aux_op_t op;platform_err_t error;
    bsp_zdt_state_t feedback;
    bool enable_confirmed; /* 本次状态确认 不因时间过去而定期读取0x3A */
} aux_status_t;
platform_err_t aux_motor_init(void);
platform_err_t aux_motor_submit(uint8_t address,aux_request_t request,uint32_t now,uint32_t *sequence);
platform_err_t aux_motor_get(uint8_t address,aux_status_t *out);
void aux_motor_stop_all(void);
bool aux_motor_is_moving(void);
platform_err_t aux_motor_refresh(uint8_t address);
/** @note 仅由已有 chassis_task 调用 不创建另一个CAN访问任务 */
void aux_motor_process(uint32_t now);
#endif
