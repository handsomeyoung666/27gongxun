#ifndef BSP_M8010_H
#define BSP_M8010_H

#include <stdint.h>
#include <stdbool.h>

#include "platform_error.h"
#include "stm32f4xx_hal.h"

typedef struct {
    uint8_t id;                  /* 电机实际 ID，取值 0～14 */
    int8_t direction;            /* 正向安装为 1，反向安装为 -1 */
    float min_angle_deg;         /* 相对零点的最小关节角度 */
    float max_angle_deg;         /* 相对零点的最大关节角度 */
    float max_command_deg_s;     /* 位置指令的最大变化率，单位度/秒 */
    float kp;                    /* 宇树协议的转子侧位置增益 */
    float kd;                    /* 宇树协议的转子侧阻尼增益 */
} bsp_m8010_config_t;

typedef struct {
    int32_t encoder_counts;
    float angle_deg;
    float speed_deg_s;
    uint32_t age_ms;
    uint8_t mode;
    uint8_t motor_error;
    bool final_target_sent;
} bsp_m8010_feedback_t;

#define BSP_M8010_MAX_GAIN 25.599f

/*
 * 单电机接口，所有函数在同一任务调用。
 * UART 专用于电机，配置 4 Mbps、8N1、RX DMA Normal，并启用 UART 和 RX DMA 中断。
 * 适用于板载自动方向 RS-485。第一帧有效停止模式反馈作为软件零点。
 * 首次调用前把机构放在选定零位。初始化成功后电机仍处于停止模式。
 */
platform_err_t bsp_m8010_init(UART_HandleTypeDef *uart, const bsp_m8010_config_t *config);

/*
 * 周期执行一轮收发，建议每 5～10 ms 调用。首次运动从最新反馈位置起步。
 * 收发失败、电机报错或运动期间反馈过期会取消本次目标，恢复后需重新设置目标。
 */
platform_err_t bsp_m8010_poll(void);

/* 读取最近一帧有效编码器反馈，换算为相对零点的输出轴角度（度）。 */
platform_err_t bsp_m8010_get_angle_deg(float *angle_deg);

/* 读取经帧头、ID 和 CRC 验证的反馈，保留电机报错帧内的诊断值。 */
platform_err_t bsp_m8010_get_feedback(bsp_m8010_feedback_t *out);

platform_err_t bsp_m8010_set_gains(float kp, float kd);

/* 一次设置运动范围、角度变化率与目标，失败时不更新现有目标。 */
platform_err_t bsp_m8010_move(float angle_deg, float min_deg, float max_deg, float rate_deg_s);

/* 取消目标并发送停止模式，成功时收到停止模式回包。 */
platform_err_t bsp_m8010_stop(void);
platform_err_t bsp_m8010_close(void);

/* 设置输出轴目标角度（度），由 poll 逐步下发并持续保持。成功表示目标已接受。 */
platform_err_t bsp_m8010_set_target_angle_deg(float angle_deg);

#endif
