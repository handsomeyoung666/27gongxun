/**
 * @file
 * @brief 机械臂上电取零、顺序动作组和停止协调
 */
#ifndef ARM_SERVICE_H
#define ARM_SERVICE_H

#include "platform_error.h"
#include <stdbool.h>
#include <stdint.h>

/** @brief 每步等待本步动作全部完成后推进 */
typedef enum {
    ARM_STEP_NONE, /* 动作尚未配置 */
    ARM_STEP_MOVE,
    ARM_STEP_GRIP_OPEN,
    ARM_STEP_GRIP_CLOSE,
    ARM_STEP_WAIT
} arm_step_kind_t;

/** @brief 移动步骤选择的轴 可用按位或组合 */
enum {
    ARM_AXIS_X = 1U << 0,
    ARM_AXIS_Z = 1U << 1,
    ARM_AXIS_R = 1U << 2
};

/** @brief 固定动作编号 由工位任务选择 */
typedef enum {
    ARM_ACTION_NONE,
    ARM_ACTION_PICK,
    ARM_ACTION_PLACE,
    ARM_ACTION_RETRACT
} arm_action_t;

/** @brief 单个动作的参数 X/Z/R 目标均为各自坐标系中的位置 */
typedef struct {
    arm_step_kind_t kind;
    union {
        struct {
            uint8_t axes;      /* ARM_AXIS_X/Z/R 的组合 */
            int32_t x_pulse;   /* X 轴相对上电零点的目标 控制脉冲 */
            int32_t z_pulse;   /* Z 轴相对上电零点的目标 控制脉冲 */
            float r_deg;       /* R 轴相对参考零点的目标 输出角度 */
        } move;
        uint32_t wait_ms;     /* 等待时间 单位毫秒 */
    } target;
    uint16_t speed_x10;       /* 本步 X/Z 共用转速 单位十分之一转每分钟 0 使用默认值 */
    uint8_t accel;            /* 本步 X/Z 共用加速度档位 0 使用默认值 */
    uint32_t timeout_ms;      /* 整步时限 单位毫秒 */
} arm_step_t;

/** @brief 机械臂服务的工作阶段 */
typedef enum {
    ARM_REFERENCING,
    ARM_READY,
    ARM_RUNNING,
    ARM_DONE,
    ARM_STOPPING,
    ARM_STOPPED,
    ARM_FAULT
} arm_phase_t;

/** @brief 状态快照，坐标分别对应各轴最近一次有效反馈 */
typedef struct {
    arm_phase_t phase;
    platform_err_t error;      /* 第一次动作错误，停止期间继续保留 */
    platform_err_t stop_error; /* 最近一次发送停止的错误 */
    uint16_t step_index;       /* 从零开始，整组完成时等于步数 */
    uint16_t step_count;
    arm_step_kind_t step_kind;
    bool reference_valid;      /* X/Z/R 参考均已建立 */
    bool x_valid;              /* X 轴反馈有效 */
    bool z_valid;              /* Z 轴反馈有效 */
    bool r_valid;              /* R 轴反馈有效 */
    bool grip_valid;           /* 夹爪最近一次读状态成功 */
    int64_t x_raw;             /* X 轴相对上电零点的反馈计数 */
    int64_t z_raw;             /* Z 轴相对上电零点的反馈计数 */
    float r_deg;               /* R 轴相对参考零点的输出角 单位度 */
    uint16_t grip_position;    /* 舵机位置原始计数 */
} arm_status_t;

/**
 * @brief 初始化服务并准备上电参考采样
 * @note 由 app_start 在创建任务前调用
 * @return 初始化结果
 */
platform_err_t arm_service_init(void);

/**
 * @brief 提交一张固件中定义的动作表
 * @param steps 顺序步骤数组 执行期间必须有效且保持内容不变
 * @param count 动作表步数
 * @return 成功表示已接收动作组 完成结果通过 arm_service_get_state 查询
 */
platform_err_t arm_service_start_group(const arm_step_t *steps, uint16_t count);

/** @brief 按动作编号启动固件动作表 由工位任务在底盘停稳后调用 */
platform_err_t arm_service_start(arm_action_t action);

/**
 * @brief 取消正在执行的动作组 或停止已完成动作的保持
 * @note 可从其他任务调用 停止结果通过 arm_service_get_state 查询
 * @return 机械臂服务已负责停止时返回真
 */
bool arm_service_stop(void);

/**
 * @brief 复制机械臂的最近状态
 * @param out 输出状态 各位置字段只在对应有效标志为真时使用
 * @return 读取结果
 */
platform_err_t arm_service_get_state(arm_status_t *out);

/** @brief 查询动作组或停止确认是否正在运行 */
bool arm_service_is_busy(void);

/** @brief 周期推进动作组，只由机械臂任务执行，可等待夹爪串口 */
void arm_service_process(void);

/** @brief 执行 R 轴请求并轮询 UART5，只由现有 chassis_host_task 调用 */
void arm_service_process_r(void);

/** @brief 为上位机单轴命令取得互斥，成功后须调用 arm_service_manual_end */
bool arm_service_manual_begin(void);

/**
 * @brief 释放单轴命令互斥
 * @param r_reference_changed R 轴是否被上位机重新设零
 * @note 由 UART5 所属任务调用 仅 R 轴需要重新采样
 */
void arm_service_manual_end(bool r_reference_changed);

#endif
