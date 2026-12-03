/**
 * @file
 * @brief WT 系列 IMU 的串口和反馈参数
 */
#ifndef BOARD_IMU_CONFIG_H
#define BOARD_IMU_CONFIG_H

/** @brief IMU 串口 HAL 句柄  */
#define BOARD_IMU_UART_HANDLE huart2

/** @brief Debug 固件启动独立 IMU 测试 设为 0 恢复完整应用 */
#define BOARD_IMU_DEBUG_LOG 1

/** @brief 主控 U9 调试接头的串口 TX 为 PC10 */
#define BOARD_IMU_DEBUG_UART_HANDLE huart4

/** @brief 一次 DMA 接收使用的缓冲长度 单位字节 */
#define BOARD_IMU_RX_BUF_LEN 88U

/** @brief 航向和角速度分别适用的有效期 单位毫秒 同时用于判断串口断流 */
#define CFG_IMU_FEEDBACK_TIMEOUT_MS 1000U

/** @brief 开机先等待现有航向输出的时间 单位毫秒 */
#define CFG_IMU_STARTUP_WAIT_MS 300U

/** @brief IMU 配置命令之间的最短间隔 单位毫秒 */
#define CFG_IMU_CONFIG_GAP_MS 20U

/** @brief 单条 IMU 配置命令发送超时 单位毫秒 */
#define CFG_IMU_CONFIG_TX_TIMEOUT_MS 10U

#endif
