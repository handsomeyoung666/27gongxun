#ifndef TEST_HOST_UART_PORT_H
#define TEST_HOST_UART_PORT_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
uint32_t HAL_GetTick(void);
bool host_uart_write(const char *data,size_t size);
bool host_uart_log_busy(void);
bool host_uart_start_log(const char *data,size_t size);
bool host_uart_faulted(void);
bool host_uart_restart(void);
bool host_uart_read(uint8_t *byte);
#endif
