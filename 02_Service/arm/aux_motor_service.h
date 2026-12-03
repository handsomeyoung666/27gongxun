/**
 * @file
 * @brief X/Z 轴 CAN 命令与反馈 供机械臂动作组和上位机单轴调试使用
 */
#ifndef GX_AUX_MOTOR_SERVICE_H
#define GX_AUX_MOTOR_SERVICE_H

#include "zdt_motor_adaption.h"

#define AUX_FEEDBACK_MS 500U
#define AUX_SPEED_LEASE_MS 300U
#define AUX_PULSE_LIMIT 999999999L

/** @brief 单轴命令类型 枚举值用于上位机协议 */
typedef enum {
    AUX_ENABLE = 1, AUX_DISABLE, AUX_STOP, AUX_SPEED, AUX_POSITION
} aux_op_t;

/** @brief 单轴命令的执行阶段 枚举值用于上位机协议 */
typedef enum {
    AUX_IDLE, AUX_QUEUED, AUX_CONFIRM, AUX_SPEED_SENT, AUX_POSITION_SENT,
    AUX_STOP_SENT, AUX_ERROR, AUX_POSITION_DONE
} aux_phase_t;

/** @brief 单轴命令及对应驱动参数 */
typedef struct {
    aux_op_t op;
    int32_t value;  /* 速度命令为有符号转速 单位十分之一转每分钟 位置命令为有符号脉冲数 */
    uint16_t speed; /* 位置命令的转速 单位十分之一转每分钟 */
    uint8_t mode;   /* ZDT 位置模式 */
    uint8_t accel;  /* ZDT 加速度档位 */
} aux_request_t;

/** @brief 同一时刻的命令状态与最近一次 CAN 反馈 */
typedef struct {
    uint8_t address;          /* 驱动 CAN 地址 */
    uint32_t sequence;       /* 命令序号 供调用方匹配执行结果 */
    aux_phase_t phase;
    aux_op_t op;
    platform_err_t error;
    bsp_zdt_state_t feedback;
    bool enable_confirmed;   /* 驱动使能已通过状态回包确认 */
} aux_status_t;

/** @brief 初始化 X/Z 轴状态并排入上电停止命令 */
platform_err_t aux_motor_init(void);

/**
 * @brief 提交单轴命令或续期同一速度命令
 * @param address 轴的 CAN 地址
 * @param request 命令及驱动参数
 * @param now 当前系统毫秒计数
 * @param sequence 输出命令序号
 * @return 成功表示请求已接收 执行结果通过 aux_motor_get 查询
 */
platform_err_t aux_motor_submit(uint8_t address, aux_request_t request, uint32_t now, uint32_t *sequence);

/** @brief 复制指定轴的状态 */
platform_err_t aux_motor_get(uint8_t address, aux_status_t *out);

/** @brief 通知两轴停止 已提交的失能命令仍按原顺序完成 */
void aux_motor_stop_all(void);

/** @brief 查询是否有速度或位置命令正在等待发送或完成 */
bool aux_motor_is_moving(void);

/** @brief 请求底盘任务查询一次指定轴的驱动状态 */
platform_err_t aux_motor_refresh(uint8_t address);

/**
 * @brief 处理两轴待发命令及驱动反馈
 * @param now 当前系统毫秒计数
 * @note 仅由 chassis_task 调用 CAN 总线在该任务中统一访问
 */
void aux_motor_process(uint32_t now);

#endif
