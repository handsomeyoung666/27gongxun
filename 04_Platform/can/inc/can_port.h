/** @file can_port.h
 *  @brief MCU CAN 通用 Port 层接口
 */
#ifndef CAN_PORT_H
#define CAN_PORT_H
#include <stdint.h>
#include "platform_error.h"

typedef enum {
    EN_CORE_CAN_ZDT = 0, /* ZDT电机总线 */
    EN_CORE_CAN_NUM
} en_core_can_t;

typedef struct {
    uint32_t id;       /* 原始CAN ID */
    uint8_t extended;  /* 1=扩展帧，0=标准帧 */
    uint8_t remote;    /* 1=远程帧，0=数据帧 */
    uint8_t dlc;       /* 数据长度 */
    uint8_t data[8];   /* 数据 */ 
} core_can_frame_t;

/**
 * @brief CAN 接收回调函数类型
 * 
 * @param frame 当前接收到的 CAN 帧
 * @param ctx   注册回调时保存的用户上下文  
 */
typedef void (*core_can_rx_cb_t)(const core_can_frame_t *frame, void *ctx);

typedef struct {
    uint32_t tx_ok_count;       /* 检查到 TXOK 的物理 CAN 帧数 */
    uint32_t tx_error_count;    /* 发送失败/超时次数 */
    uint32_t arbitration_loss_count; /* 本次邮箱完成时 ALST；不等于物理断线 */
    uint32_t bus_error_count;   /* 本次邮箱完成时 TERR 或发送前 Bus-Off */
    uint32_t tx_timeout_count;  /* 等邮箱/等待完成的总时间达到上限 */
    uint32_t abort_timeout_count; /* send 清理或 stop 的 Abort 等待超时 */
    uint32_t abort_error_count; /* HAL Abort API 返回非 OK */
    uint32_t last_tsr;          /* 最近发送结果判定时 TSR，Abort 前采集 */
    uint32_t last_tx_error_tsr; /* 最近失败 TSR；后续成功不覆盖 */
    uint32_t last_tx_mailbox;   /* 最近发送的 HAL mailbox mask；未提交为 0 */
    uint32_t rx_count;          /* 接收的物理 CAN 帧数 */
    uint32_t rx_error_count;    /* HAL 读取失败或帧长度异常 */
    uint32_t rx_overrun_count;  /* 接收溢出次数 */
    uint32_t last_hal_error;    /* 上一次 HAL 错误 */
    uint32_t last_esr;          /* 上一次错误状态寄存器 */
    uint8_t started;            /* 是否已启动 */
    uint8_t faulted;            /* 是否故障 */
    core_can_frame_t last_rx;   /* 最后接收到的 CAN 帧 */
} core_can_diag_t;

/**
 * @brief 注册 CAN RX 回调
 *
 * @param id 逻辑 CAN 总线
 * @param cb 接收回调，不能为空
 * @param ctx 用户上下文，可为空
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_ALREADY_INIT
 */
platform_err_t core_can_reg_rx(en_core_can_t id, core_can_rx_cb_t cb, void *ctx);

/**
 * @brief 配置接收滤波器并启动 CAN
 *
 * @param id 逻辑 CAN 总线
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_ALREADY_INIT
 */
platform_err_t core_can_start(en_core_can_t id);

/**
 * @brief 停止 CAN 总线
 *
 * @param id 逻辑 CAN 总线
 *
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_stop(en_core_can_t id);

/**
 * @brief 等待 Bus-Off 恢复或重新初始化已锁存故障的端口
 * @note 由 CAN 所属任务在取消运动命令后调用 保留接收回调和诊断计数
 */
platform_err_t core_can_recover(en_core_can_t id);

/**
 * @brief 有界阻塞发送一帧经典 CAN
 *
 * @param id         逻辑 CAN 总线
 * @param frame      待发送 CAN 帧
 * @param timeout_ms 最大等待时间，必须 > 0
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_TIMEOUT/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_send(en_core_can_t id, const core_can_frame_t *frame,
                             uint32_t timeout_ms);

/**
 * @brief 轮询接收 FIFO0
 *
 * @param id         逻辑 CAN 总线
 * @retval PLATFORM_ERR_OK 轮询成功
 * @retval PLATFORM_ERR_BUSY 本轮读取未完成 可在下一轮重试
 * @retval PLATFORM_ERR_FAIL Bus-Off 或端口故障锁存
 * @retval PLATFORM_ERR_NOT_INITIALIZED 端口尚未启动
 */
platform_err_t core_can_poll(en_core_can_t id);

/**
 * @brief 读取 CAN Port 诊断信息快照（短 PRIMASK 临界区，一致复制）
 * 
 * @param id 逻辑 CAN 总线
 * @param out 输出诊断信息
 * @retval PLATFORM_ERR_OK/PLATFORM_ERR_PARAM/PLATFORM_ERR_NOT_INIT
 */
platform_err_t core_can_get_diag(en_core_can_t id, core_can_diag_t *out);

/**
 * @brief 获取 Port 使用的毫秒时间基准
 *
 * 当前 STM32F407 实现直接返回 HAL_GetTick()。
 */
uint32_t core_can_get_tick_ms(void);

#endif
