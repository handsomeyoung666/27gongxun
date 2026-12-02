/**
 * @file
 * @brief 上位机串口字节收发接口
 */
#ifndef HOST_UART_PORT_H
#define HOST_UART_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32f4xx_hal.h"

/** @brief 清空接收数据并重新开启串口接收 */
bool host_uart_restart(void);

/** @brief 检查串口错误或接收队列溢出 */
bool host_uart_faulted(void);

/**
 * @brief 读取一个已接收字节
 * @param byte 字节输出
 * @return 是否取到字节
 */
bool host_uart_read(uint8_t *byte);

/**
 * @brief 发送完整应答
 * @param data 发送数据
 * @param size 数据长度
 * @return 串口发送是否完成
 */
bool host_uart_write(const char *data, size_t size);

/** @brief 检查日志发送是否仍占用 UART4，超时只中止发送 */
bool host_uart_log_busy(void);

/** @brief 启动中断发送，调用方须保持数据有效直至 host_uart_log_busy 返回 false */
bool host_uart_start_log(const char *data, size_t size);

/**
 * @brief 从全局 HAL 串口回调接收错误事件
 * @param uart 触发错误的串口句柄
 */
void host_uart_on_error(UART_HandleTypeDef *uart);

#endif
