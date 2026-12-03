/**
 * @file
 * @brief WT 系列 IMU 反馈接口和调试校准
 * @note 先初始化 CubeMX 串口和 DMA 再由同一个任务调用本模块
 */
#ifndef WT_IMU_ADAPTION_H
#define WT_IMU_ADAPTION_H

#include <stdbool.h>
#include <stdint.h>
#include "platform_error.h"

typedef struct {
    float yaw_deg;            /* 传感器航向角 单位度 */
    float gyro_z_dps;         /* 传感器 Z 轴角速度 单位度每秒 */
    uint32_t yaw_ms;          /* 航向样本接收时间 毫秒 */
    uint32_t gyro_z_ms;       /* 角速度样本接收时间 毫秒 */
    uint32_t yaw_sequence;   /* 每收到一条有效航向样本递增 */
    uint32_t gyro_z_sequence; /* 每收到一条有效角速度样本递增 */
    bool yaw_valid;           /* 航向已收到且未过期 */
    bool gyro_z_valid;        /* 角速度已收到且未过期 */
} bsp_imu_state_t;

/**
 * @brief 开始接收 IMU 主动上报的数据
 * @return 串口接收启动结果
 */
platform_err_t bsp_imu_init(void);

/**
 * @brief 处理 DMA 接收块并更新航向和角速度缓存
 * @return 模块初始化状态或串口恢复结果
 */
platform_err_t bsp_imu_poll(void);

/**
 * @brief 读取航向和角速度快照
 * @param out 快照输出 两种数据需分别检查有效标志
 * @return 接口调用结果
 */
platform_err_t bsp_imu_get_state(bsp_imu_state_t *out);

/**
 * @brief 在静止时请求一次 0x48 航向零偏校准
 * @note 由调试任务调用 后续通过 bsp_imu_poll 发送指令及处理回包
 * @return 请求是否受理
 */
platform_err_t bsp_imu_start_yaw_calibration(void);

/** @brief 查询本次校准结果 正在校准时返回 BUSY 回读为零时返回 OK */
platform_err_t bsp_imu_yaw_calibration_result(void);

#endif
