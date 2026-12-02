/**
 * @file
 * @brief 底盘上位机串口配置
 */
#ifndef BOARD_HOST_CONFIG_H
#define BOARD_HOST_CONFIG_H

/** @brief 上位机使用的 CubeMX 串口句柄 */
#define BOARD_HOST_UART_HANDLE huart4

/** @brief 上位机解析任务的目标运行周期 单位毫秒 */
#define BOARD_HOST_PERIOD_MS 5U

/** @brief 接收心跳间隔达到此值时退出会话并停车 单位毫秒 */
#define BOARD_HOST_WATCHDOG_MS 350U

/** @brief 单个串口应答允许占用的最长发送时间 单位毫秒 */
#define BOARD_HOST_TX_TIMEOUT_MS 40U

/** @brief UART4 日志的周期与中断发送超时，单位毫秒 */
#define BOARD_HOST_R_LOG_PERIOD_MS 200U
#define BOARD_HOST_LOG_TX_TIMEOUT_MS 32U

#endif
