/**
 * @file
 * @brief STM32F407 CAN 端口板级参数
 * @note 发送和接收均由 CAN 端口轮询处理
 */

#ifndef BOARD_CAN_CONFIG_H
#define BOARD_CAN_CONFIG_H

/** @brief 声明 CubeMX CAN 外设句柄的生成头文件 */
#define CFG_CAN_HAL_HEADER          "can.h"

/** @brief CAN1 物理句柄 对应 PD0 接收和 PD1 发送 波特率为每秒五百千比特 */
#define CFG_CAN_HAL_HANDLE          hcan1

/** @brief 复位 CAN1 邮箱和接收队列 保留时钟和引脚配置 */
#define CFG_CAN_FORCE_RESET()       __HAL_RCC_CAN1_FORCE_RESET()
#define CFG_CAN_RELEASE_RESET()     __HAL_RCC_CAN1_RELEASE_RESET()

/** @brief CAN 接收过滤器使用的组编号 */
#define CFG_CAN_FILTER_BANK         0U

/** @brief 通用 CAN 发送超时预留值 单位毫秒 当前发送由调用方传入超时 */
#define CFG_CAN_TX_TIMEOUT_MS       20U

/** @brief 发送取消后等待邮箱释放的最大时间 单位毫秒 */
#define CFG_CAN_ABORT_TIMEOUT_MS    2U

/** @brief CAN 故障恢复未成功时的重试间隔 单位毫秒 */
#define CFG_CAN_RECOVERY_RETRY_MS   100U

/** @brief 单次轮询从接收 FIFO 取出的最大 CAN 帧数 */
#define CFG_CAN_POLL_BUDGET         8U

#endif
