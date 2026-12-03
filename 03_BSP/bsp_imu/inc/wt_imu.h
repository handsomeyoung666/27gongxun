/**
 * @file
 * @brief WT 系列 IMU 航向和 Z 轴角速度帧解析
 */
#ifndef WT_IMU_H
#define WT_IMU_H

#include <stdint.h>

#define WT_IMU_FRAME_LEN 11U

typedef enum {
    WT_IMU_NO_SAMPLE = 0,
    WT_IMU_YAW,
    WT_IMU_GYRO_Z,
    WT_IMU_REGISTER_REPLY
} wt_imu_sample_kind_t;

typedef struct {
    uint8_t frame[WT_IMU_FRAME_LEN];
    uint8_t size;
} wt_imu_parser_t;

/**
 * @brief 加入一个字节并在校验通过后输出有效样本
 * @param parser 解析状态 使用前清零
 * @param byte 串口收到的下一个字节
 * @param value 航向角单位为度 角速度单位为度每秒
 * @return 样本类型 寄存器应答保留在 parser->frame 中
 */
wt_imu_sample_kind_t wt_imu_push_byte(wt_imu_parser_t *parser, uint8_t byte, float *value);

#endif
