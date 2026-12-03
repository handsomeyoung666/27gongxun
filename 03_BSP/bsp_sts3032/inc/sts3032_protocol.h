#ifndef STS3032_PROTOCOL_H
#define STS3032_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STS3032_HEADER_BYTE       0xFFU
#define STS3032_INST_PING         0x01U
#define STS3032_INST_READ        0x02U
#define STS3032_INST_WRITE       0x03U

/* 常用控制与状态寄存器地址。 */
#define STS3032_ADDR_TORQUE       0x28U
#define STS3032_ADDR_POSITION     0x2AU
#define STS3032_ADDR_TIME         0x2CU
#define STS3032_ADDR_SPEED        0x2EU
#define STS3032_ADDR_TORQUE_LIMIT 0x30U
#define STS3032_ADDR_STATUS       0x38U
#define STS3032_ADDR_ERROR        0x41U
#define STS3032_ADDR_MOVING       0x42U

#define STS3032_TORQUE_LIMIT_MAX  1000U

#define STS3032_POSITION_MIN      0U
#define STS3032_POSITION_MAX      4095U
#define STS3032_POSITION_CENTER   2048U
#define STS3032_ID_MAX            253U
#define STS3032_FRAME_MAX         32U

/* 生成协议要求的按位取反累加校验。 */
uint8_t sts3032_checksum(uint8_t id, uint8_t length,
                         uint8_t instruction, const uint8_t *params,
                         uint8_t param_len);

/* 生成 Ping、读寄存器和写寄存器数据帧。 */
size_t sts3032_make_ping(uint8_t id, uint8_t *out, size_t capacity);
size_t sts3032_make_read(uint8_t id, uint8_t address, uint8_t length,
                         uint8_t *out, size_t capacity);
size_t sts3032_make_write(uint8_t id, uint8_t address, const uint8_t *data,
                          uint8_t data_len, uint8_t *out, size_t capacity);

/* 校验返回帧并取出错误码和参数区。 */
int sts3032_parse_status(const uint8_t *frame, size_t frame_len,
                         uint8_t expected_id, uint8_t *error_code,
                         const uint8_t **params, uint8_t *param_len);

#ifdef __cplusplus
}
#endif

#endif
