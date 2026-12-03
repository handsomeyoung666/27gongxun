/**
 * @file
 * @brief 用 CMSIS RTOS2 调度应用任务
 */
#include "app_main.h"
#include "board_imu_config.h"
#include "cmsis_os2.h"

#if defined(DEBUG) && BOARD_IMU_DEBUG_LOG

#include "host_uart_port.h"
#include "usart.h"
#include "wt_imu_adaption.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define IMU_DEBUG_POLL_MS 5U
#define IMU_DEBUG_LOG_MS 100U
#define DEBUG_OUT(...) debug_out(__VA_ARGS__)

/** @brief 将一行调试文本写到 U9 串口 */
static void debug_out(const char *format, ...)
{
    char line[96];
    va_list args;
    va_start(args, format);
    const int size = vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    if (size > 0 && (size_t)size < sizeof(line)) {
        (void)HAL_UART_Transmit(&BOARD_IMU_DEBUG_UART_HANDLE, (const uint8_t *)line, (uint16_t)size, 20U);
    }
}

/** @brief 将有效读数格式化为三位小数 失效时显示 NA */
static void format_imu_value(char *text, size_t size, float value, bool valid)
{
    if (!valid) {
        (void)snprintf(text, size, "NA");
        return;
    }
    const long scaled = lroundf(value * 1000.0f);
    const long magnitude = scaled < 0 ? -scaled : scaled;
    (void)snprintf(text, size, "%s%ld.%03ld", scaled < 0 ? "-" : "",
                   magnitude / 1000L, magnitude % 1000L);
}

/** @brief 从 U9 串口接收带行尾的 CAL 命令 */
static bool read_calibration_command(void)
{
    static char command[3];
    static unsigned length;
    if (host_uart_faulted()) {
        length = 0U;
        (void)host_uart_restart();
    }
    uint8_t byte;
    for (unsigned i = 0U; i < 32U && host_uart_read(&byte); ++i) {
        if (byte == '\r' || byte == '\n') {
            const bool matched = length == sizeof(command) && memcmp(command, "CAL", sizeof(command)) == 0;
            length = 0U;
            if (matched) return true;
        } else if (length <= sizeof(command)) {
            if (length < sizeof(command)) command[length] = (char)byte;
            ++length;
        }
    }
    return false;
}

/** @brief 独立运行 IMU 接收和串口日志 */
static void imu_debug_task(void *argument)
{
    (void)argument;
    const uint32_t period = (osKernelGetTickFreq() * IMU_DEBUG_POLL_MS + 999U) / 1000U;
    uint32_t last_log_ms = HAL_GetTick();
    bool started = false;
    bool calibrating = false;
    DEBUG_OUT("[IMU] serial test started. Keep still and send CAL + Enter to calibrate.\r\n");
    for (;;) {
        if (!started) started = bsp_imu_init() == PLATFORM_ERR_OK;
        bsp_imu_state_t imu = {0};
        if (started && bsp_imu_poll() == PLATFORM_ERR_OK) {
            (void)bsp_imu_get_state(&imu);
        }
        if (read_calibration_command()) {
            const platform_err_t result = bsp_imu_start_yaw_calibration();
            if (result == PLATFORM_ERR_OK) {
                calibrating = true;
                DEBUG_OUT("[IMU] CAL started, keep still for about 21 s.\r\n");
            } else {
                DEBUG_OUT("[IMU] CAL unavailable (error=%d).\r\n", (int)result);
            }
        }
        if (calibrating) {
            const platform_err_t result = bsp_imu_yaw_calibration_result();
            if (result == PLATFORM_ERR_OK) {
                DEBUG_OUT("[IMU] CAL OK: register 0x48 = 0x0000.\r\n");
            } else if (result != PLATFORM_ERR_BUSY) {
                DEBUG_OUT("[IMU] CAL not confirmed (error=%d).\r\n", (int)result);
            }
            calibrating = result == PLATFORM_ERR_BUSY;
        }
        const uint32_t now = HAL_GetTick();
        if (now - last_log_ms >= IMU_DEBUG_LOG_MS) {
            last_log_ms = now;
            char yaw[18], gyro_z[18];
            format_imu_value(yaw, sizeof(yaw), imu.yaw_deg, imu.yaw_valid);
            format_imu_value(gyro_z, sizeof(gyro_z), imu.gyro_z_dps, imu.gyro_z_valid);
            DEBUG_OUT("[IMU] yaw_deg=%s gyro_z_dps=%s\r\n", yaw, gyro_z);
        }
        (void)osDelay(period);
    }
}

platform_err_t app_start(void)
{
    const osThreadAttr_t attr = {.name = "imu_debug", .stack_size = 2048U, .priority = osPriorityNormal};
    return osThreadNew(imu_debug_task, NULL, &attr) != NULL ? PLATFORM_ERR_OK : PLATFORM_ERR_NO_MEMORY;
}

#else

#include "arm_service.h"
#include "board_chassis_config.h"
#include "bsp_qr.h"
#include "bsp_sts3032.h"
#include "bsp_tjc.h"
#include "chassis_host.h"
#include "chassis_service.h"
#include "navigation_service.h"
#include "aux_motor_service.h"
#include "main.h"

/**
 * @brief 初始化底盘服务并按板级周期运行
 * @param argument CMSIS RTOS2 任务参数 当前未使用
 */
static void chassis_task(void *argument)
{
    (void)argument;
    if (chassis_init() != PLATFORM_ERR_OK) {
        Error_Handler();
        return;
    }
    const uint32_t period = (osKernelGetTickFreq() * CHASSIS_PERIOD_MS + 999U) / 1000U;
    const uint32_t rx_period = (osKernelGetTickFreq() + 999U) / 1000U;
    uint32_t deadline = osKernelGetTickCount();
    for (;;) {
        if ((int32_t)(osKernelGetTickCount() - deadline) >= 0) {
            chassis_step();
            aux_motor_process(HAL_GetTick());
            deadline += period;
            if ((int32_t)(osKernelGetTickCount() - deadline) >= 0) {
                deadline = osKernelGetTickCount() + period;
            }
        } else {
            /* 同一任务约每1ms排空接收 控制和位置查询仍按20ms执行 */
            chassis_receive_poll();
        }
        (void)osDelay(rx_period);
    }
}

static void navigation_task(void *argument)
{
    (void)argument;
    const uint32_t delay=(osKernelGetTickFreq()*10U+999U)/1000U;
    for (;;) {
        nav_service_process(HAL_GetTick());
        (void)osDelay(delay);
    }
}

/**
 * @brief 每 10 毫秒推进机械臂动作组 夹爪串口等待由本任务承担
 * @param argument CMSIS RTOS2 任务参数 当前未使用
 */
static void arm_task(void *argument)
{
    (void)argument;
    const uint32_t period = (osKernelGetTickFreq() * 10U + 999U) / 1000U;
    for (;;) {
        arm_service_process();
        (void)osDelay(period);
    }
}

static void qr_display_task(void *argument)
{
    (void)argument;
    static const char *const widgets[] = {"t0", "t2", "t3", "t4"};
    _Static_assert(sizeof widgets / sizeof widgets[0] == BSP_QR_GROUP_COUNT,
                   "A display widget is required for each QR group");
    const uint32_t period = (osKernelGetTickFreq() * 10U + 999U) / 1000U;

    while (bsp_qr_start() != PLATFORM_ERR_OK) {
        (void)osDelay(period);
    }

    bsp_qr_code_t code;
    unsigned next_group = BSP_QR_GROUP_COUNT;
    for (;;) {
        if (bsp_qr_read(&code)) {
            next_group = 0U;
        }
        /* 发送失败时下次重试，有新扫码结果时从第一组重新发送。 */
        while (next_group < BSP_QR_GROUP_COUNT &&
               bsp_tjc_set_text(widgets[next_group], code.group[next_group]) == PLATFORM_ERR_OK) {
            ++next_group;
        }
        (void)osDelay(period);
    }
}

platform_err_t app_start(void)
{
    const platform_err_t nav_init=nav_service_init();
    if (nav_init != PLATFORM_ERR_OK) return nav_init;
    const platform_err_t aux_init=aux_motor_init();
    if(aux_init!=PLATFORM_ERR_OK)return aux_init;
    const platform_err_t sts_init = bsp_sts3032_init();
    if (sts_init != PLATFORM_ERR_OK) return sts_init;
    const platform_err_t arm_init = arm_service_init();
    if (arm_init != PLATFORM_ERR_OK) return arm_init;
    const osThreadAttr_t arm_attr = {.name = "arm", .stack_size = 3072U, .priority = osPriorityBelowNormal};
    const osThreadAttr_t attr = {
        .name = "chassis",
        .stack_size = 3072U,
        .priority = osPriorityAboveNormal
    };
    const osThreadAttr_t nav_attr={.name="navigation",.stack_size=4096U,.priority=osPriorityBelowNormal};
    const osThreadAttr_t host_attr = {
        .name = "chassis_host",
        .stack_size = 3072U,
        .priority = osPriorityNormal
    };
    const osThreadAttr_t qr_display_attr = {
        .name = "qr_display",
        .stack_size = 1536U,
        .priority = osPriorityLow
    };
    if (osThreadNew(chassis_task, NULL, &attr) == NULL ||
        osThreadNew(chassis_host_task, NULL, &host_attr) == NULL ||
        osThreadNew(navigation_task, NULL, &nav_attr) == NULL ||
        osThreadNew(arm_task, NULL, &arm_attr) == NULL ||
        osThreadNew(qr_display_task, NULL, &qr_display_attr) == NULL) {
        return PLATFORM_ERR_NO_MEMORY;
    }
    return PLATFORM_ERR_OK;
}

#endif
