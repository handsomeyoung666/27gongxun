/**
 *  @file zdt_can.h
 *  @brief ZDT 自由协议与经典 CAN 的格式转换
 */
#ifndef ZDT_CAN_H
#define ZDT_CAN_H
#include <stdint.h>
#include "zdt_cmd.h"

/* ZDT CAN 协议包 */
typedef struct {
    uint32_t ext_id;   /* 扩展帧 ID */
    uint8_t dlc;       /* 当前CAN帧有效数据长度 */
    uint8_t data[8];   /* CAN数据帧 */
} zdt_can_packet_t;

/**
 * @brief 发送一个 CAN 包的回调函数
 * @param ctx 上下文指针，用户自定义
 * @param packet 要发送的 CAN 包
 */
typedef zdt_status_t (*zdt_can_send_packet_fn)(void *ctx,
                                             const zdt_can_packet_t *packet);
/**
 * @brief 计算一条逻辑帧要几包
 * @param logical_size  完整的逻辑帧长度
 */
uint16_t zdt_can_packet_count(uint16_t logical_size);

/**
 * @brief 将逻辑帧拆分为一包 CAN 帧
 * @param frame 逻辑帧数据
 * @param size 逻辑帧长度
 * @param packet_index 要拆出的包编号，从 0 开始
 * @param out 输出的 CAN 包
 */
zdt_status_t zdt_can_pack(const uint8_t *frame, uint16_t size,
                          uint16_t packet_index, zdt_can_packet_t *out);

/**
 * @brief 将逻辑帧拆分为多包 CAN 帧并发送
 * @param frame 逻辑帧数据
 * @param size 逻辑帧长度
 * @param send_packet 发送单包的回调函数
 * @param ctx 上下文指针，用户自定义
 */
zdt_status_t zdt_can_send(const uint8_t *frame, uint16_t size,
                          zdt_can_send_packet_fn send_packet, void *ctx);

/**
 * @brief 将 CAN 包解码为逻辑帧
 * @param packet 输入的 CAN 包
 * @param out 输出的逻辑帧，容量至少 8
 * @param size 输出的逻辑帧长度
 */
zdt_status_t zdt_can_unwrap(const zdt_can_packet_t *packet,
                            uint8_t out[8], uint16_t *size);
#endif
