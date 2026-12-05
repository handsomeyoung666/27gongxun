/**
 * @file
 * @brief 读取板级槽位配置并将 ZDT 电机对象接入 CAN 端口
 */
#include "zdt_motor_adaption.h"

#include <stddef.h>
#include <string.h>
#include "board_zdt_config.h"
#include "can_port.h"
#include "zdt_can.h"
#include "zdt_motor.h"

typedef struct {
    bool present;
    uint8_t addr;
    zdt_dir_t dir;
} zdt_slot_config_t;

/* 数组下标为逻辑槽位 表项保存实际地址和安装方向 */
static const zdt_slot_config_t slots[] = {
    {CFG_ZDT_SLOT0_PRESENT, CFG_ZDT_SLOT0_ADDR, CFG_ZDT_SLOT0_DIR},
    {CFG_ZDT_SLOT1_PRESENT, CFG_ZDT_SLOT1_ADDR, CFG_ZDT_SLOT1_DIR},
    {CFG_ZDT_SLOT2_PRESENT, CFG_ZDT_SLOT2_ADDR, CFG_ZDT_SLOT2_DIR},
    {CFG_ZDT_SLOT3_PRESENT, CFG_ZDT_SLOT3_ADDR, CFG_ZDT_SLOT3_DIR},
    [CFG_ZDT_X_SLOT] = {CFG_ZDT_SLOT4_PRESENT, CFG_ZDT_SLOT4_ADDR, CFG_ZDT_SLOT4_DIR},
    [CFG_ZDT_Z_SLOT] = {CFG_ZDT_SLOT5_PRESENT, CFG_ZDT_SLOT5_ADDR, CFG_ZDT_SLOT5_DIR}
};

_Static_assert(sizeof slots / sizeof slots[0] == CFG_ZDT_MOTOR_COUNT,
               "ZDT slot table must match CFG_ZDT_MOTOR_COUNT");
_Static_assert(CFG_ZDT_CHASSIS_MOTOR_COUNT <= ZDT_GROUP_MAX, "Too many chassis group members");
_Static_assert(CFG_ZDT_X_SLOT >= CFG_ZDT_CHASSIS_MOTOR_COUNT &&
               CFG_ZDT_Z_SLOT >= CFG_ZDT_CHASSIS_MOTOR_COUNT &&
               CFG_ZDT_X_SLOT < CFG_ZDT_MOTOR_COUNT && CFG_ZDT_Z_SLOT < CFG_ZDT_MOTOR_COUNT &&
               CFG_ZDT_X_SLOT != CFG_ZDT_Z_SLOT, "Invalid ZDT axis slots");

static zdt_motor_t motors[CFG_ZDT_MOTOR_COUNT];
static zdt_group_t chassis_group;
static bsp_zdt_state_t states[CFG_ZDT_MOTOR_COUNT];
static bool rx_registered; /* 启动失败重试时复用已注册的接收回调 */
static bool active;
static platform_err_t send_error; /* 保存本次发送的端口错误供公开接口返回 */

/**
 * @brief 将协议层状态转为平台错误码
 * @param status 协议层处理结果
 * @return 对应的平台错误码
 */
static platform_err_t status_to_platform(zdt_status_t status)
{
    switch (status) {
    case ZDT_OK:        return PLATFORM_ERR_OK;
    case ZDT_ERR_PARAM: return PLATFORM_ERR_PARAM;
    case ZDT_ERR_INIT:  return PLATFORM_ERR_NOT_INITIALIZED;
    case ZDT_ERR_RES:   return PLATFORM_ERR_NO_RESOURCE;
    default:            return PLATFORM_ERR_FAIL;
    }
}

/**
 * @brief 将协议分包结果转换为 CAN 扩展数据帧并发送
 * @param ctx CAN 分包回调上下文 此处未使用
 * @param packet 协议层生成的单个 CAN 数据包
 * @return 单包发送结果
 */
static zdt_status_t send_can_packet(void *ctx, const zdt_can_packet_t *packet)
{
    (void)ctx;
    core_can_frame_t frame = {
        .id = packet->ext_id,
        .extended = 1U,
        .dlc = packet->dlc
    };
    memcpy(frame.data, packet->data, packet->dlc);
    send_error = core_can_send(CFG_ZDT_CAN, &frame, CFG_ZDT_CAN_TX_TIMEOUT_MS);
    if (send_error != PLATFORM_ERR_OK) {
        return ZDT_ERR;
    }

    /* 两次发送之间处理已有回包 避免接收队列积压 */
    (void)core_can_poll(CFG_ZDT_CAN);
    return ZDT_OK;
}

/**
 * @brief 按统一的 CAN 分包规则发送 ZDT 逻辑帧
 * @param frame 待发送的完整逻辑帧
 * @param size 逻辑帧的字节数
 * @return 分包或发送结果
 */
static zdt_status_t send_group(const uint8_t *frame, uint16_t size)
{
    return zdt_can_send(frame, size, send_can_packet, NULL);
}

/**
 * @brief 将单机命令交给共用的 CAN 分包发送函数
 * @param motor 单机对象 电机地址已由协议层写入逻辑帧
 * @param frame 待发送的完整单机逻辑帧
 * @param size 逻辑帧的字节数
 * @return 分包或发送结果
 */
static zdt_status_t send_motor(zdt_motor_t *motor, const uint8_t *frame,
                               uint16_t size)
{
    (void)motor;
    return send_group(frame, size);
}

/**
 * @brief 在 CAN 轮询上下文中按地址分发回包并更新反馈
 * @param frame CAN 端口收到的数据帧
 * @param ctx 注册回调时传入的上下文 此处未使用
 */
static void receive_can_frame(const core_can_frame_t *frame, void *ctx)
{
    (void)ctx;
    if (frame->extended == 0U || frame->remote != 0U ||
        frame->dlc == 0U || frame->dlc > sizeof frame->data ||
        frame->id > 0xFFFFU) {
        return;
    }

    /* 从扩展帧标识符提取电机地址并查找已装配的槽位 */
    const uint8_t addr = (uint8_t)(frame->id >> 8);
    uint32_t slot = 0U;
    while (slot < CFG_ZDT_MOTOR_COUNT &&
           (!slots[slot].present || slots[slot].addr != addr)) {
        ++slot;
    }
    if (slot == CFG_ZDT_MOTOR_COUNT) {
        return;
    }

    zdt_can_packet_t packet = {.ext_id = frame->id, .dlc = frame->dlc};
    memcpy(packet.data, frame->data, frame->dlc);
    uint8_t logical_frame[8];
    uint16_t size = 0U;
    zdt_rx_t reply = {0};
    bsp_zdt_state_t *state = &states[slot];
    /* 无效帧计入历史 保留最近有效反馈和设备状态。 */
    if (zdt_can_unwrap(&packet, logical_frame, &size) != ZDT_OK ||
        zdt_motor_parse(&motors[slot], logical_frame, size, &reply) != ZDT_OK) {
        state->latched_faults |= BSP_ZDT_FAULT_PROTOCOL;
        return;
    }

    if (reply.kind == ZDT_RX_PARAM_ERR || reply.kind == ZDT_RX_FMT_ERR) {
        const uint8_t fault = reply.kind == ZDT_RX_PARAM_ERR
            ? BSP_ZDT_FAULT_DEVICE : BSP_ZDT_FAULT_PROTOCOL;
        state->latched_faults |= fault;
        if (reply.code == ZDT_CODE_POS_RPT || reply.code == ZDT_CODE_FLAGS ||
            reply.code == ZDT_CODE_ENCODER) {
            /* 查询被拒绝不更新反馈 由反馈时效和新状态决定是否停车。 */
            if (reply.code == ZDT_CODE_POS_RPT && slot < CFG_ZDT_CHASSIS_MOTOR_COUNT) {
                state->flags_refresh_pending = true;
            }
        } else {
            /* 运动、使能等命令被拒绝时仍走故障路径。 */
            state->faults |= fault;
        }
        return;
    }

    switch (reply.kind) {
    case ZDT_RX_POS:
        state->position_raw = reply.position_raw;
        state->position_ms = core_can_get_tick_ms();
        ++state->position_sequence;
        state->position_valid = true;
        break;
    case ZDT_RX_FLAGS:
        state->flags = reply.flags;
        state->latched_flags |= reply.flags & (ZDT_FLAG_STALL | ZDT_FLAG_PROTECT);
        state->flags_ms = core_can_get_tick_ms();
        ++state->flags_sequence;
        state->flags_valid = true;
        state->flags_refresh_pending = false;
        /* 掉电标记由用户置位并在掉电重启时清零 此处只保留原值 */
        if ((reply.flags & (ZDT_FLAG_STALL | ZDT_FLAG_PROTECT)) != 0U) {
            state->faults |= BSP_ZDT_FAULT_DEVICE;
        } else {
            state->faults = 0U;
        }
        break;
    default:
        break;
    }
    state->latched_faults |= state->faults;
}

platform_err_t bsp_zdt_init(void)
{
    if (active) {
        return PLATFORM_ERR_OK;
    }

    /* 先装配单电机和电机组 再注册回包处理并启动总线 */
    zdt_status_t status = zdt_group_inst(&chassis_group, send_group);
    if (status != ZDT_OK) {
        return status_to_platform(status);
    }
    for (uint32_t slot = 0U; slot < CFG_ZDT_MOTOR_COUNT; ++slot) {
        if (!slots[slot].present) {
            continue;
        }
        /* 总线上的电机地址必须唯一才能把回包归到对应槽位 */
        for (uint32_t other = 0U; other < slot; ++other) {
            if (slots[other].present && slots[other].addr == slots[slot].addr) {
                return PLATFORM_ERR_PARAM;
            }
        }
        status = zdt_motor_inst(&motors[slot], slots[slot].addr, slots[slot].dir, send_motor);
        if (status != ZDT_OK) {
            return status_to_platform(status);
        }
        /* 底盘同步组只绑定四轮 X 轴和 Z 轴通过单机接口控制 */
        if (slot < CFG_ZDT_CHASSIS_MOTOR_COUNT) {
            status = zdt_group_bind(&chassis_group, (uint16_t)slot, &motors[slot]);
            if (status != ZDT_OK) {
                return status_to_platform(status);
            }
        }
    }

    if (!rx_registered) {
        platform_err_t err = core_can_reg_rx(CFG_ZDT_CAN, receive_can_frame, NULL);
        if (err != PLATFORM_ERR_OK) {
            return err;
        }
        rx_registered = true;
    }

    platform_err_t err = core_can_start(CFG_ZDT_CAN);
    active = err == PLATFORM_ERR_OK;
    return err;
}

platform_err_t bsp_zdt_poll(void)
{
    if (!active) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    const platform_err_t result = core_can_poll(CFG_ZDT_CAN);
    if (result != PLATFORM_ERR_OK && result != PLATFORM_ERR_BUSY) {
        /* 断链后的运动和使能判断必须使用新回包 诊断历史与序号继续保留。 */
        for (uint32_t slot = 0U; slot < CFG_ZDT_MOTOR_COUNT; ++slot) {
            states[slot].position_valid = false;
            states[slot].flags_valid = false;
            states[slot].flags = 0U;
        }
    }
    return result;
}

platform_err_t bsp_zdt_recover(void)
{
    return active ? core_can_recover(CFG_ZDT_CAN) : PLATFORM_ERR_NOT_INITIALIZED;
}

/**
 * @brief 检查槽位有效性和 CAN 启动状态
 * @param slot 逻辑电机槽位
 * @return 槽位检查结果
 */
static platform_err_t check_slot(uint32_t slot)
{
    if (slot >= CFG_ZDT_MOTOR_COUNT) {
        return PLATFORM_ERR_PARAM;
    }
    if (!active) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    return slots[slot].present ? PLATFORM_ERR_OK : PLATFORM_ERR_NO_RESOURCE;
}

/**
 * @brief 检查槽位并执行单电机命令
 * @param slot 逻辑电机槽位
 * @param command 对应的单电机协议函数
 * @return 调用结果 优先保留 CAN 端口的发送错误
 */
static platform_err_t motor_command(uint32_t slot,
                                    zdt_status_t (*command)(zdt_motor_t *))
{
    platform_err_t err = check_slot(slot);
    if (err != PLATFORM_ERR_OK) {
        return err;
    }
    send_error = PLATFORM_ERR_OK;
    const zdt_status_t status = command(&motors[slot]);
    return send_error != PLATFORM_ERR_OK ? send_error : status_to_platform(status);
}

platform_err_t bsp_zdt_enable(uint32_t slot)
{
    return motor_command(slot, zdt_motor_enable);
}

platform_err_t bsp_zdt_disable(uint32_t slot)
{
    return motor_command(slot, zdt_motor_disable);
}

platform_err_t bsp_zdt_stop(uint32_t slot)
{
    return motor_command(slot, zdt_motor_stop_now);
}

platform_err_t bsp_zdt_set_speed_x10(uint32_t slot, int16_t speed_x10, uint8_t accel)
{
    const platform_err_t err = check_slot(slot);
    if (err != PLATFORM_ERR_OK) {
        return err;
    }
    send_error = PLATFORM_ERR_OK;
    const zdt_status_t status = zdt_motor_run_speed(&motors[slot], speed_x10, accel);
    return send_error != PLATFORM_ERR_OK ? send_error : status_to_platform(status);
}

platform_err_t bsp_zdt_run_position(uint32_t slot, zdt_pos_mode_t mode,
                                    int32_t pulse, uint16_t rpm_x10, uint8_t accel)
{
    if ((unsigned)mode > (unsigned)ZDT_POS_REL_NOW) {
        return PLATFORM_ERR_PARAM;
    }
    const platform_err_t err = check_slot(slot);
    if (err != PLATFORM_ERR_OK) {
        return err;
    }
    send_error = PLATFORM_ERR_OK;
    const zdt_status_t status = zdt_motor_run_pos(&motors[slot], mode, pulse, rpm_x10, accel);
    return send_error != PLATFORM_ERR_OK ? send_error : status_to_platform(status);
}

platform_err_t bsp_zdt_set_group_speed_x10(const int16_t *speed_x10,
                                          uint32_t count, uint8_t accel)
{
    if (speed_x10 == NULL || count != CFG_ZDT_CHASSIS_MOTOR_COUNT) {
        return PLATFORM_ERR_PARAM;
    }
    if (!active) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (chassis_group.count != count) {
        return PLATFORM_ERR_NO_RESOURCE;
    }

    /* 按四轮一组发送 0xAA 逻辑帧 由电机在整组收齐后同步执行 */
    send_error = PLATFORM_ERR_OK;
    const zdt_status_t status = zdt_group_run_speed_x10(
        &chassis_group, speed_x10, (uint8_t)count, accel);
    return send_error != PLATFORM_ERR_OK ? send_error : status_to_platform(status);
}

platform_err_t bsp_zdt_request_position(uint32_t slot)
{
    return motor_command(slot, zdt_motor_read_pos);
}

platform_err_t bsp_zdt_request_flags(uint32_t slot)
{
    const platform_err_t result = motor_command(slot, zdt_motor_request_flags);
    if (result == PLATFORM_ERR_OK) {
        states[slot].flags_refresh_pending = false;
    }
    return result;
}

platform_err_t bsp_zdt_get_state(uint32_t slot, bsp_zdt_state_t *out)
{
    if (out == NULL) {
        return PLATFORM_ERR_PARAM;
    }
    const platform_err_t err = check_slot(slot);
    if (err == PLATFORM_ERR_OK) {
        *out = states[slot];
        out->address = slots[slot].addr;
    }
    return err;
}
