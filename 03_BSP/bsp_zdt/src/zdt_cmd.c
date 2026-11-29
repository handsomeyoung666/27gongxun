/**
 * @file    zdt_cmd.c
 * @brief   ZDT_X42S（FW_Emm）协议组帧 / 返回帧解析
 *
 * @note
 *  本层只负责统一构建 Addr + Code + Payload + 0x6B
 */
#include "zdt_cmd.h"

#include <string.h>

/* ------------------------------- 协议常量 ------------------------------- */
#define ZDT_CHK                0x6BU   /* 固定校验字节 */
#define ZDT_SYNC_NOW           0x00U   /* 立即执行 */
#define ZDT_SYNC_BUF           0x01U   /* 缓存，等待 00 FF 66 6B */

#define ZDT_CODE_ENABLE        0xF3U   /* 电机使能 */
#define ZDT_CODE_SPEED         0xF6U   /* 电机速度 */
#define ZDT_CODE_POSITION      0xFDU   /* 电机位置 */
#define ZDT_CODE_HOME          0x9AU   /* 电机回原点 */
#define ZDT_CODE_REPORT        0x11U   /* 状态报告 */
#define ZDT_CODE_POS_RPT       0x36U   /* 位置报告 */
#define ZDT_CODE_MULTI         0xAAU   /* 多电机控制 */
#define ZDT_CODE_SYNC          0xFFU   /* 同步 */

#define ZDT_AST_ENABLE         0xABU   /* 使能命令辅助字节 */
#define ZDT_AST_REPORT         0x18U   /* 查询/上报命令辅助字节 */
#define ZDT_AST_SYNC           0x66U   /* 同步命令辅助字节 */

#define ZDT_RET_ACK            0x02U   /* 命令接收/执行确认 */
#define ZDT_RET_HOME_IDLE      0x12U   /* 回原点空闲 */
#define ZDT_RET_LIMIT_IDLE     0x22U   /* 限位空闲 */
#define ZDT_RET_PARAM_ERR      0xE2U   /* 参数错误 */
#define ZDT_RET_FMT_ERR        0xEEU   /* 格式错误 */
#define ZDT_RET_DONE           0x9FU   /* 执行完成 */

#define ZDT_POS_FRAME_LEN      8U      /* 位置数据帧长度 */
#define ZDT_ENC_FRAME_LEN      5U      /* 编码器数据帧长度 */
#define ZDT_RSP_FRAME_LEN      4U      /* 响应数据帧长度 */
#define ZDT_MULTI_HEAD_LEN     4U      /* 多电机控制头部长度 */
#define ZDT_SUB_MIN_LEN        3U      /* 子命令最小长度 */

/* ------------------------------- 字节序工具 ------------------------------- */
/** @brief 大端写入 16 位无符号值。 */
static void write_u16_be(uint8_t *buf, uint16_t val)
{
    buf[0] = (uint8_t)(val >> 8);
    buf[1] = (uint8_t)(val & 0xFFU);
}

/** @brief 大端写入 32 位无符号值。 */
static void write_u32_be(uint8_t *buf, uint32_t val)
{
    buf[0] = (uint8_t)((val >> 24) & 0xFFU);
    buf[1] = (uint8_t)((val >> 16) & 0xFFU);
    buf[2] = (uint8_t)((val >> 8) & 0xFFU);
    buf[3] = (uint8_t)(val & 0xFFU);
}

/** @brief 大端读取 32 位无符号值。 */
static uint32_t read_u32_be(const uint8_t *buf)
{
    return ((uint32_t)buf[0] << 24) |
           ((uint32_t)buf[1] << 16) |
           ((uint32_t)buf[2] << 8) |
           ((uint32_t)buf[3]);
}

/**
 * @brief 封装普通单机帧：addr + code + payload + 0x6B。
 * @note  普通单机命令拒绝 addr=0；广播同步由专用接口构建。
 */
static zdt_status_t build_frame(uint8_t *buf, uint16_t cap, uint8_t addr,
                                uint8_t code, const uint8_t *payload,
                                uint16_t plen, uint16_t *len)
{
    uint16_t total = (uint16_t)(plen + 3U);

    // 0.校验输出缓存、长度指针、单机地址与容量
    if ((buf == NULL) || (len == NULL)) {
        return ZDT_ERR_PARAM;
    }
    if (addr == ZDT_ADDR_BROADCAST) {
        return ZDT_ERR_PARAM;
    }
    if (total > cap) {
        return ZDT_ERR_RES;
    }

    // 1.写入地址、功能码、可选数据区和固定 0x6B 校验
    buf[0] = addr;
    buf[1] = code;
    if ((payload != NULL) && (plen > 0U)) {
        (void)memcpy(&buf[2], payload, plen);
    }
    buf[2U + plen] = ZDT_CHK;
    // 2.返回最终帧长度
    *len = total;
    return ZDT_OK;
}

/**
 * @brief 速度模式公共组帧实现
 * @param spd 其中 rpm_x10=205 表示 20.5 RPM
 * @param sync 0=立即执行，1=缓存等待同步触发
 */
static zdt_status_t build_speed_frame(uint8_t *buf, uint16_t cap,
                                      uint8_t addr,
                                      const zdt_speed_t *spd,
                                      uint8_t sync,
                                      uint16_t *len)
{
    uint8_t payload[5];

    // 0.校验速度、方向和同步标志
    if ((spd == NULL) || (spd->rpm_x10 > ZDT_RPM_X10_MAX) ||
        ((uint8_t)spd->dir > (uint8_t)ZDT_DIR_CCW) ||
        (sync > ZDT_SYNC_BUF)) {
        return ZDT_ERR_PARAM;
    }

    // 1.填写 F6 数据区：方向 + 0.1RPM速度值 + 加速度 + sync
    payload[0] = (uint8_t)spd->dir;
    write_u16_be(&payload[1], spd->rpm_x10);
    payload[3] = spd->accel;
    payload[4] = sync;
    return build_frame(buf, cap, addr, ZDT_CODE_SPEED, payload, 5U, len);
}

/**
 * @brief  构建使能/失能控制帧（0xF3，sync=0）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  on      true=使能，false=失能
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_enable(uint8_t *buf, uint16_t cap, uint8_t addr,
                            bool on, uint16_t *len)
{
    uint8_t payload[3];

    payload[0] = ZDT_AST_ENABLE;
    payload[1] = on ? 0x01U : 0x00U;
    payload[2] = ZDT_SYNC_NOW;
    return build_frame(buf, cap, addr, ZDT_CODE_ENABLE, payload, 3U, len);
}

/**
 * @brief  构建单机速度模式帧（0xF6，sync=0，立即执行）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  spd     速度参数；rpm_x10=205 表示 20.5 RPM
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_speed(uint8_t *buf, uint16_t cap, uint8_t addr,
                           const zdt_speed_t *spd, uint16_t *len)
{
    return build_speed_frame(buf, cap, addr, spd, ZDT_SYNC_NOW, len);
}

/**
 * @brief  构建单机同步缓存速度帧（0xF6，sync=1）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  spd     速度参数；rpm_x10 以 0.1 RPM 为 1 LSB
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note   本帧只写入驱动器同步缓存，不立即运动；最后必须发送 00 FF 66 6B。
 */
zdt_status_t zdt_cmd_speed_buffered(uint8_t *buf, uint16_t cap, uint8_t addr,
                                    const zdt_speed_t *spd, uint16_t *len)
{
    return build_speed_frame(buf, cap, addr, spd, ZDT_SYNC_BUF, len);
}

/**
 * @brief  构建官方广播多机同步触发帧：00 FF 66 6B
 * @param  buf/cap 输出缓存与容量
 * @param  len     输出帧长度，成功时固定为 4
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_sync_all(uint8_t *buf, uint16_t cap, uint16_t *len)
{
    if ((buf == NULL) || (len == NULL)) {
        return ZDT_ERR_PARAM;
    }
    if (cap < 4U) {
        return ZDT_ERR_RES;
    }

    /* 官方多机同步运动命令：00 FF 66 6B。 */
    buf[0] = ZDT_ADDR_BROADCAST;
    buf[1] = ZDT_CODE_SYNC;
    buf[2] = ZDT_AST_SYNC;
    buf[3] = ZDT_CHK;
    *len = 4U;
    return ZDT_OK;
}

/**
 * @brief  构建位置模式帧（0xFD，当前接口 sync=0）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  pos     位置参数；其中 rpm_x10 以 0.1 RPM 为 1 LSB
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_pos(uint8_t *buf, uint16_t cap, uint8_t addr,
                         const zdt_pos_t *pos, uint16_t *len)
{
    uint8_t payload[10];

    // 0.校验位置模式参数；S_Vel_IS 同样作用于 rpm_x10
    if ((pos == NULL) || (pos->rpm_x10 > ZDT_RPM_X10_MAX) ||
        ((uint8_t)pos->dir > (uint8_t)ZDT_DIR_CCW) ||
        ((uint8_t)pos->mode > (uint8_t)ZDT_POS_REL_NOW)) {
        return ZDT_ERR_PARAM;
    }

    // 1.填写 FD 数据区
    payload[0] = (uint8_t)pos->dir;
    write_u16_be(&payload[1], pos->rpm_x10);
    payload[3] = pos->accel;
    write_u32_be(&payload[4], pos->pulse);
    payload[8] = (uint8_t)pos->mode;
    payload[9] = ZDT_SYNC_NOW;
    return build_frame(buf, cap, addr, ZDT_CODE_POSITION,
                       payload, 10U, len);
}

/**
 * @brief  构建触发回零帧（0x9A，当前接口 sync=0）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  mode    回零模式
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_home(uint8_t *buf, uint16_t cap, uint8_t addr,
                          zdt_home_mode_t mode, uint16_t *len)
{
    uint8_t payload[2];

    if ((uint8_t)mode > (uint8_t)ZDT_HOME_PWRLOSS) {
        return ZDT_ERR_PARAM;
    }

    payload[0] = (uint8_t)mode;
    payload[1] = ZDT_SYNC_NOW;
    return build_frame(buf, cap, addr, ZDT_CODE_HOME, payload, 2U, len);
}

/**
 * @brief  构建 0x11 定时上报配置帧
 * @param  buf/cap   输出缓存与容量
 * @param  addr      电机地址
 * @param  period_ms 上报周期，单位 ms
 * @param  len       输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_report(uint8_t *buf, uint16_t cap, uint8_t addr,
                            uint16_t period_ms, uint16_t *len)
{
    uint8_t payload[4];

    payload[0] = ZDT_AST_REPORT;
    payload[1] = ZDT_CODE_POS_RPT;
    write_u16_be(&payload[2], period_ms);
    return build_frame(buf, cap, addr, ZDT_CODE_REPORT, payload, 4U, len);
}

/**
 * @brief  构建读取实时位置帧（0x36，无数据区）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_read_pos(uint8_t *buf, uint16_t cap, uint8_t addr,
                              uint16_t *len)
{
    return build_frame(buf, cap, addr, ZDT_CODE_POS_RPT, NULL, 0U, len);
}

/**
 * @brief  构建读取经过线性化校准的单圈绝对编码器值帧（0x31，无数据区）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_read_encoder(uint8_t *buf, uint16_t cap, uint8_t addr,
                                  uint16_t *len)
{
    return build_frame(buf, cap, addr, ZDT_CODE_ENCODER, NULL, 0U, len);
}

/**
 * @brief  构建读取电机状态标志帧（0x3A，无数据区）
 * @param  buf/cap 输出缓存与容量
 * @param  addr    电机地址
 * @param  len     输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_read_flags(uint8_t *buf, uint16_t cap, uint8_t addr,
                                uint16_t *len)
{
    return build_frame(buf, cap, addr, ZDT_CODE_FLAGS, NULL, 0U, len);
}

/**
 * @brief  初始化 X42S 0xAA 多电机拼帧器
 * @param  mb      拼帧器对象
 * @param  buf/cap 外部整帧缓存与容量
 * @retval ZDT_OK / ZDT_ERR_PARAM
 *
 * @note 初始写入：
 *      00 AA 00 00
 * 最后的总字节数在 zdt_multi_done() 中统一回填。
 */
zdt_status_t zdt_multi_init(zdt_multi_t *mb, uint8_t *buf, uint16_t cap)
{
    if ((mb == NULL) || (buf == NULL) ||
        (cap < (ZDT_MULTI_HEAD_LEN + 1U))) {
        return ZDT_ERR_PARAM;
    }

    mb->buf = buf;
    mb->cap = cap;
    mb->len = ZDT_MULTI_HEAD_LEN;

    buf[0] = ZDT_ADDR_BROADCAST;
    buf[1] = ZDT_CODE_MULTI;
    buf[2] = 0x00U; /* 总字节数高字节，done 时回填 */
    buf[3] = 0x00U; /* 总字节数低字节，done 时回填 */
    return ZDT_OK;
}

/**
 * @brief  向 0xAA 多电机帧追加一条完整子命令
 * @param  mb      拼帧器
 * @param  sub     已组好的完整子命令
 * @param  sub_len 子命令长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_multi_add_raw(zdt_multi_t *mb,
                               const uint8_t *sub,
                               uint16_t sub_len)
{
    uint32_t required;

    if ((mb == NULL) || (mb->buf == NULL) || (sub == NULL)) {
        return ZDT_ERR_PARAM;
    }
    if ((sub_len < ZDT_SUB_MIN_LEN) ||
        (sub[0] == ZDT_ADDR_BROADCAST) ||
        (sub[sub_len - 1U] != ZDT_CHK)) {
        return ZDT_ERR_PARAM;
    }

    /*
     * +1 为最终外层 0x6B 预留空间。
     * 先提升到 uint32_t 计算，避免 uint16_t 加法回绕。
     */
    required = (uint32_t)mb->len + (uint32_t)sub_len + 1U;
    if (required > (uint32_t)mb->cap) {
        return ZDT_ERR_RES;
    }

    (void)memcpy(&mb->buf[mb->len], sub, sub_len);
    mb->len = (uint16_t)(mb->len + sub_len);
    return ZDT_OK;
}

/**
 * @brief  向 0xAA 多电机帧追加一条 FW_Emm F6 速度子命令
 * @param  mb   拼帧器
 * @param  addr 电机地址
 * @param  spd  速度参数，1 LSB=0.1 RPM
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 *
 * @note
 *  0xAA 与“传统多机同步 FF66”是两套独立机制。
 *  这里把完整 F6(sync=0) 子命令装进一个 0xAA 外层帧，
 *  四轮控制由 X42S 在收到这一条多电机帧后处理；
 *  不再为这一组速度额外发送 00 FF 66 6B。
 */
zdt_status_t zdt_multi_add_speed(zdt_multi_t *mb,
                                 uint8_t addr,
                                 const zdt_speed_t *spd)
{
    uint8_t sub[8U];
    uint16_t sub_len = 0U;
    zdt_status_t ret;

    ret = build_speed_frame(sub, (uint16_t)sizeof(sub),
                            addr, spd, ZDT_SYNC_NOW, &sub_len);
    if (ret != ZDT_OK) {
        return ret;
    }

    return zdt_multi_add_raw(mb, sub, sub_len);
}

/**
 * @brief  完成 X42S 0xAA 多电机整帧
 * @param  mb  拼帧器
 * @param  len 输出最终整帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 *
 * @note
 *  手册中的“总字节数”包含：
 *      00 AA + 2字节长度 + 全部子命令 + 最后外层 6B。
 */
zdt_status_t zdt_multi_done(zdt_multi_t *mb, uint16_t *len)
{
    uint16_t total;

    if ((mb == NULL) || (mb->buf == NULL) || (len == NULL)) {
        return ZDT_ERR_PARAM;
    }
    if ((mb->len < ZDT_MULTI_HEAD_LEN) ||
        ((uint32_t)mb->len + 1U > (uint32_t)mb->cap)) {
        return ZDT_ERR_RES;
    }

    mb->buf[mb->len] = ZDT_CHK;
    mb->len = (uint16_t)(mb->len + 1U);
    total = mb->len;

    write_u16_be(&mb->buf[2], total);
    *len = total;
    return ZDT_OK;
}

/**
 * @brief  解析一帧 ZDT 返回（实时位置 / ACK / 完成 / 错误）
 * @param  data 返回帧起始地址
 * @param  len  当前可用字节数
 * @param  out  解析结果
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR
 * @note   优先匹配更具体的 8 字节 0x36 位置帧，再匹配 4 字节通用应答。
 *         这里只按协议符号解析位置；电机安装方向补偿留给 zdt_motor 层完成。
 */
zdt_status_t zdt_decode(const uint8_t *data, uint16_t len, zdt_rx_t *out)
{
    // 0.校验输入并清空旧解析结果
    if ((data == NULL) || (out == NULL)) {
        return ZDT_ERR_PARAM;
    }

    out->kind  = ZDT_RX_NONE;
    out->addr  = 0U;
    out->code  = 0U;
    out->position_raw = 0;
    out->encoder_raw  = 0U;
    out->flags = 0U;

    // 1.优先尝试解析实时位置：addr 36 sign position(4B) 6B
    if ((len >= ZDT_POS_FRAME_LEN) && (data[1] == ZDT_CODE_POS_RPT) &&
        (data[2] <= 1U) && (data[7] == ZDT_CHK)) {
        uint32_t mag = read_u32_be(&data[3]);

        out->kind = ZDT_RX_POS;
        out->addr = data[0];
        out->code = ZDT_CODE_POS_RPT;
        out->position_raw = (data[2] == 0U) ? (int64_t)mag : -(int64_t)mag;
        return ZDT_OK;
    }

    // 2.解析单圈绝对编码器值：addr 31 enc_hi enc_lo 6B (5 字节)
    if ((len >= ZDT_ENC_FRAME_LEN) && (data[1] == ZDT_CODE_ENCODER) &&
        (data[4] == ZDT_CHK)) {
        out->kind = ZDT_RX_ENCODER;
        out->addr = data[0];
        out->code = ZDT_CODE_ENCODER;
        out->encoder_raw = ((uint16_t)data[2] << 8) | (uint16_t)data[3];
        return ZDT_OK;
    }

    // 3.解析电机状态标志：addr 3A flags 6B (4 字节)
    // 注意：3A 返回的 flags 值（如 0x02 到位）是状态标志，绝不能识别为通用 ACK
    if ((len >= ZDT_RSP_FRAME_LEN) && (data[1] == ZDT_CODE_FLAGS) &&
        (data[3] == ZDT_CHK)) {
        out->addr = data[0];
        out->code = ZDT_CODE_FLAGS;
        /* Query failures share the four-byte format; never refresh flags. */
        if (data[2] == ZDT_RET_PARAM_ERR) {
            out->kind = ZDT_RX_PARAM_ERR;
            return ZDT_OK;
        }
        if (data[2] == ZDT_RET_FMT_ERR) {
            out->kind = ZDT_RX_FMT_ERR;
            return ZDT_OK;
        }
        if ((data[2] & 0x40U) != 0U) return ZDT_ERR; /* reserved bit6 */
        out->kind = ZDT_RX_FLAGS;
        out->flags = data[2];
        return ZDT_OK;
    }

    // 4.再尝试解析通用 4 字节应答：addr code status 6B
    if ((len >= ZDT_RSP_FRAME_LEN) && (data[3] == ZDT_CHK)) {
        out->addr = data[0];
        out->code = data[1];

        /* 0x31 错误短回复 (E2/EE) 作为错误/失败处理，绝不能识别为编码器 */
        if (data[1] == ZDT_CODE_ENCODER) {
            if (data[2] == ZDT_RET_PARAM_ERR) {
                out->kind = ZDT_RX_PARAM_ERR;
                return ZDT_OK;
            }
            if (data[2] == ZDT_RET_FMT_ERR) {
                out->kind = ZDT_RX_FMT_ERR;
                return ZDT_OK;
            }
            return ZDT_ERR;
        }

        switch (data[2]) {
        case ZDT_RET_ACK:
            out->kind = ZDT_RX_ACK;
            return ZDT_OK;
        case ZDT_RET_HOME_IDLE:
            out->kind = ZDT_RX_HOME_IDLE;
            return ZDT_OK;
        case ZDT_RET_LIMIT_IDLE:
            out->kind = ZDT_RX_LIMIT_IDLE;
            return ZDT_OK;
        case ZDT_RET_PARAM_ERR:
            out->kind = ZDT_RX_PARAM_ERR;
            return ZDT_OK;
        case ZDT_RET_FMT_ERR:
            out->kind = ZDT_RX_FMT_ERR;
            return ZDT_OK;
        case ZDT_RET_DONE:
            out->kind = ZDT_RX_DONE;
            return ZDT_OK;
        default:
            break;
        }
    }

    return ZDT_ERR;
}

/* 追加接口：不改变已有 UART 逻辑帧 API。 */
zdt_status_t zdt_cmd_stop(uint8_t *buf, uint16_t cap, uint8_t addr,
                           uint16_t *len)
{
    const uint8_t payload[] = {0x98U, 0x00U};
    return build_frame(buf, cap, addr, 0xFEU, payload, sizeof(payload), len);
}
