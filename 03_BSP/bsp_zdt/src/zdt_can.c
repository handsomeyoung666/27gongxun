#include "zdt_can.h"
#include <stddef.h>
#include <string.h>


/**
 * @brief 计算一条逻辑帧要几包
 * @param logical_size  完整的逻辑帧长度
 */
uint16_t zdt_can_packet_count(uint16_t logical_size)
{
    if (logical_size < 3U || logical_size > ZDT_MULTI_FRAME_MAX) return 0U;
    /* 去掉地址和功能码后，剩余内容包含最后一个 6B；每包放 7 字节。 */
    return (uint16_t)((logical_size - 2U + 6U) / 7U);
}

/**
 * @brief 将逻辑帧拆分为对应CAN 帧
 * @param frame 逻辑帧数据
 * @param size 逻辑帧长度
 * @param packet_index 要拆出的包编号，从 0 开始
 * @param out 输出的 CAN 包
 */
zdt_status_t zdt_can_pack(const uint8_t *frame, uint16_t size,
                          uint16_t packet_index, zdt_can_packet_t *out)
{
    uint16_t offset, count;
    if (frame == NULL || out == NULL || zdt_can_packet_count(size) == 0U ||
        packet_index >= zdt_can_packet_count(size)) return ZDT_ERR_PARAM;
    if (frame[size - 1U] != 0x6BU) return ZDT_ERR_PARAM;
    offset = (uint16_t)(2U + packet_index * 7U);
    count = (uint16_t)(size - offset);
    if (count > 7U) count = 7U;
    memset(out, 0, sizeof(*out));
    out->ext_id = ((uint32_t)frame[0] << 8) | (uint32_t)packet_index;
    out->data[0] = frame[1];
    memcpy(&out->data[1], &frame[offset], count);
    out->dlc = (uint8_t)(count + 1U);
    return ZDT_OK;
}

/**
 * @brief 将一条逻辑帧拆分为多包 CAN 帧并发送
 * @param frame 逻辑帧数据
 * @param size 逻辑帧长度
 * @param send_packet 发送单包的回调函数
 * @param ctx 上下文指针，用户自定义
 */
zdt_status_t zdt_can_send(const uint8_t *frame, uint16_t size,
                          zdt_can_send_packet_fn send_packet, void *ctx)
{
    uint16_t i, count;
    zdt_can_packet_t packet;
    zdt_status_t ret;
    if (send_packet == NULL || frame == NULL ||
        (count = zdt_can_packet_count(size)) == 0U) return ZDT_ERR_PARAM;
    for (i = 0U; i < count; ++i) {
        ret = zdt_can_pack(frame, size, i, &packet);
        if (ret != ZDT_OK) return ret;
        ret = send_packet(ctx, &packet);
        if (ret != ZDT_OK) return ret; /* 失败立即停止，不自动重发整条运动命令 */
    }
    return ZDT_OK;
}

/**
 * @brief 将 CAN 包解码为逻辑帧
 * @param packet 输入的 CAN 包
 * @param out 输出的逻辑帧，容量至少 8
 * @param size 输出的逻辑帧长度
 */
zdt_status_t zdt_can_unwrap(const zdt_can_packet_t *packet,
                            uint8_t out[8], uint16_t *size)
{
    zdt_rx_t decoded;
    uint8_t addr;
    if (packet == NULL || out == NULL || size == NULL) return ZDT_ERR_PARAM;
    *size = 0U;
    if (packet->ext_id > 0xFFFFU || (packet->ext_id & 0xFFU) != 0U)
        return ZDT_ERR;
    addr = (uint8_t)(packet->ext_id >> 8);
    if (addr == 0U) return ZDT_ERR;
    /* 位置完整返回为 7 字节 CAN 数据；编码器完整返回为 4 字节；状态标志与其他通用返回为 3 字节。 */
    if (packet->dlc == 7U) {
        if (packet->data[0] != 0x36U || packet->data[1] > 1U ||
            packet->data[6] != 0x6BU) return ZDT_ERR;
    } else if (packet->dlc == 4U) {
        /* 0x31 编码器完整返回：31 enc_hi enc_lo 6B */
        if (packet->data[0] != 0x31U || packet->data[3] != 0x6BU) return ZDT_ERR;
    } else if (packet->dlc == 3U) {
        if (packet->data[2] != 0x6BU) return ZDT_ERR;
        /* 0x31 的短回复必须是 E2/EE 错误帧，不能作为编码器处理 */
        if (packet->data[0] == 0x31U) {
            if (packet->data[1] != 0xE2U && packet->data[1] != 0xEEU) {
                return ZDT_ERR;
            }
        }
    } else return ZDT_ERR;
    out[0] = addr;
    memcpy(&out[1], packet->data, packet->dlc);
    if (zdt_decode(out, (uint16_t)(packet->dlc + 1U), &decoded) != ZDT_OK)
        return ZDT_ERR;
    *size = (uint16_t)(packet->dlc + 1U);
    return ZDT_OK;
}
