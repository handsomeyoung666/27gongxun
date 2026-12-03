/**
 * @file
 * @brief 沿用工程一的 WT 子帧校验和物理量换算
 */
#include "wt_imu.h"

#include <stdbool.h>
#include <string.h>

#define WT_IMU_FRAME_HEAD 0x55U
#define WT_IMU_ID_GYRO 0x52U
#define WT_IMU_ID_ANGLE 0x53U
#define WT_IMU_ID_REGISTER 0x5FU
#define WT_IMU_GYRO_FS 2000.0f
#define WT_IMU_ANGLE_FS 180.0f
#define WT_IMU_RAW_FS 32768.0f
#define WT_IMU_Z_OFFSET 6U

/**
 * @brief 校验前十个字节累加和
 * @param frame 候选子帧
 * @return 校验是否通过
 */
static bool checksum_ok(const uint8_t *frame)
{
    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < WT_IMU_FRAME_LEN - 1U; ++i) {
        sum = (uint8_t)(sum + frame[i]);
    }
    return sum == frame[WT_IMU_FRAME_LEN - 1U];
}

/**
 * @brief 校验失败时保留可能属于下一帧的后缀
 * @param parser 当前子帧解析状态
 */
static void resync(wt_imu_parser_t *parser)
{
    uint8_t offset = 1U;
    while (offset < WT_IMU_FRAME_LEN && parser->frame[offset] != WT_IMU_FRAME_HEAD) {
        ++offset;
    }
    parser->size = WT_IMU_FRAME_LEN - offset;
    if (parser->size != 0U) {
        memmove(parser->frame, &parser->frame[offset], parser->size);
    }
}

wt_imu_sample_kind_t wt_imu_push_byte(wt_imu_parser_t *parser, uint8_t byte, float *value)
{
    if (parser->size == 0U && byte != WT_IMU_FRAME_HEAD) {
        return WT_IMU_NO_SAMPLE;
    }
    parser->frame[parser->size++] = byte;
    if (parser->size < WT_IMU_FRAME_LEN) {
        return WT_IMU_NO_SAMPLE;
    }
    if (!checksum_ok(parser->frame)) {
        resync(parser);
        return WT_IMU_NO_SAMPLE;
    }

    parser->size = 0U;
    const uint8_t type = parser->frame[1];
    if (type == WT_IMU_ID_REGISTER) {
        return WT_IMU_REGISTER_REPLY;
    }
    if (type != WT_IMU_ID_ANGLE && type != WT_IMU_ID_GYRO) {
        return WT_IMU_NO_SAMPLE;
    }

    const uint8_t *z = &parser->frame[WT_IMU_Z_OFFSET];
    const int16_t raw = (int16_t)(((uint16_t)z[1] << 8U) | z[0]);
    const float scale = type == WT_IMU_ID_ANGLE ? WT_IMU_ANGLE_FS : WT_IMU_GYRO_FS;
    *value = (float)raw * scale / WT_IMU_RAW_FS;
    return type == WT_IMU_ID_ANGLE ? WT_IMU_YAW : WT_IMU_GYRO_Z;
}
