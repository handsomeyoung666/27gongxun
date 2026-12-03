/**
 * @file
 * @brief 用 CMSIS RTOS2 调度应用任务
 */
#include "app_main.h"

#include "arm_service.h"
#include "board_chassis_config.h"
#include "bsp_qr.h"
#include "bsp_sts3032.h"
#include "bsp_tjc.h"
#include "chassis_host.h"
#include "chassis_service.h"
#include "navigation_service.h"
#include "aux_motor_service.h"
#include "cmsis_os2.h"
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
    const osThreadAttr_t nav_attr={.name="navigation",.stack_size=4096U,.priority=osPriorityBelowNormal};
    const osThreadAttr_t attr = {
        .name = "chassis",
        .stack_size = 3072U,
        .priority = osPriorityAboveNormal
    };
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
