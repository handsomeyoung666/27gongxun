#include "sts3032_protocol.h"

#include <string.h>

static size_t make_packet(uint8_t id, uint8_t instruction,
                          const uint8_t *params, uint8_t param_len,
                          uint8_t *out, size_t capacity)
{
    /* Length 字段包含指令字节、参数区和校验字节。 */
    uint8_t length = (uint8_t)(param_len + 2U);
    size_t total = (size_t)length + 4U;
    if (out == NULL || id > STS3032_ID_MAX || capacity < total || total > STS3032_FRAME_MAX ||
        param_len > STS3032_FRAME_MAX - 6U || (param_len != 0U && params == NULL)) {
        return 0U;
    }
    out[0] = STS3032_HEADER_BYTE;
    out[1] = STS3032_HEADER_BYTE;
    out[2] = id;
    out[3] = length;
    out[4] = instruction;
    if (param_len != 0U && params != NULL) {
        memcpy(&out[5], params, param_len);
    }
    out[5U + param_len] = sts3032_checksum(id, length, instruction,
                                            params, param_len);
    return total;
}

uint8_t sts3032_checksum(uint8_t id, uint8_t length,
                         uint8_t instruction, const uint8_t *params,
                         uint8_t param_len)
{
    if (param_len != 0U && params == NULL) return 0U;
    uint8_t sum = (uint8_t)(id + length + instruction);
    uint8_t i;
    for (i = 0U; i < param_len; ++i) {
        sum = (uint8_t)(sum + params[i]);
    }
    return (uint8_t)~sum;
}

size_t sts3032_make_ping(uint8_t id, uint8_t *out, size_t capacity)
{
    return make_packet(id, STS3032_INST_PING, NULL, 0U, out, capacity);
}

size_t sts3032_make_read(uint8_t id, uint8_t address, uint8_t length,
                         uint8_t *out, size_t capacity)
{
    if (length == 0U || length > STS3032_FRAME_MAX - 6U ||
        (uint16_t)address + length > 256U) return 0U;
    uint8_t params[2] = {address, length};
    return make_packet(id, STS3032_INST_READ, params, 2U, out, capacity);
}

size_t sts3032_make_write(uint8_t id, uint8_t address, const uint8_t *data,
                          uint8_t data_len, uint8_t *out, size_t capacity)
{
    uint8_t params[STS3032_FRAME_MAX - 6U];
    if (data_len == 0U || (uint16_t)address + data_len > 256U ||
        data_len > (uint8_t)(sizeof(params) - 1U) ||
        (data_len != 0U && data == NULL)) {
        return 0U;
    }
    params[0] = address;
    if (data_len != 0U) {
        memcpy(&params[1], data, data_len);
    }
    return make_packet(id, STS3032_INST_WRITE, params,
                       (uint8_t)(data_len + 1U), out, capacity);
}

int sts3032_parse_status(const uint8_t *frame, size_t frame_len,
                         uint8_t expected_id, uint8_t *error_code,
                         const uint8_t **params, uint8_t *param_len)
{
    uint8_t length;
    uint8_t count;
    uint8_t checksum;

    /* 返回帧格式：FF FF ID LENGTH ERROR PARAMS CHECKSUM。 */
    if (frame == NULL || expected_id > STS3032_ID_MAX || frame_len < 6U || frame_len > STS3032_FRAME_MAX ||
        frame[0] != STS3032_HEADER_BYTE || frame[1] != STS3032_HEADER_BYTE ||
        frame[2] != expected_id) {
        return -1;
    }
    length = frame[3];
    if (length < 2U || (size_t)length + 4U != frame_len) {
        /* The fifth byte is the device error/status field. */
        return -2;
    }
    count = (uint8_t)(length - 2U);
    checksum = sts3032_checksum(frame[2], length, frame[4],
                                &frame[5], count);
    if (checksum != frame[5U + count]) {
        return -3;
    }
    if (error_code != NULL) {
        *error_code = frame[4];
    }
    if (params != NULL) {
        *params = &frame[5];
    }
    if (param_len != NULL) {
        *param_len = count;
    }
    return 0;
}
