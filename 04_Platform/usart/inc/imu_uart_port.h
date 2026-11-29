/**
 * @file
 * @brief IMU 串口 DMA 接收端口
 * @note 初始化 恢复和读取由同一个任务调用
 */
#ifndef IMU_UART_PORT_H
#define IMU_UART_PORT_H

#include <stdbool.h>
#include <stdint.h>
#include "board_imu_config.h"
#include "platform_error.h"

typedef struct {
    uint8_t bytes[BOARD_IMU_RX_BUF_LEN];
    uint16_t size;
    uint32_t received_ms;
    uint32_t generation; /* 队列丢包或 UART 出错时递增 */
} imu_uart_chunk_t;

/**
 * @brief 启动板级配置指定的串口 DMA 接收
 * @return 初始化结果
 */
platform_err_t imu_uart_start(void);

/**
 * @brief 从任务上下文向 IMU 串口发送数据
 * @param data 待发送字节
 * @param size 数据长度
 * @return 串口发送结果
 */
platform_err_t imu_uart_write(const uint8_t *data, uint16_t size);

/**
 * @brief 在任务上下文中恢复因错误中断的 DMA 接收
 * @return 接收就绪或恢复失败
 */
platform_err_t imu_uart_recover(void);

/**
 * @brief 取出最早一块已接收的数据
 * @param out 接收块输出
 * @return 是否取到新的接收块
 */
bool imu_uart_take(imu_uart_chunk_t *out);

/**
 * @brief 读取接收时间戳所用的毫秒时钟
 * @return 当前毫秒计数
 */
uint32_t imu_uart_now_ms(void);

#endif
