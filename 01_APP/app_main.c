/**
 * @file
 * @brief 用 CMSIS RTOS2 调度底盘任务
 */
#include "app_main.h"

#include "board_chassis_config.h"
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

platform_err_t app_start(void)
{
    const platform_err_t nav_init=nav_service_init();
    if (nav_init != PLATFORM_ERR_OK) return nav_init;
    const platform_err_t aux_init=aux_motor_init();
    if(aux_init!=PLATFORM_ERR_OK)return aux_init;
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
    if (osThreadNew(chassis_task, NULL, &attr) == NULL ||
        osThreadNew(chassis_host_task, NULL, &host_attr) == NULL ||
        osThreadNew(navigation_task, NULL, &nav_attr) == NULL) {
        return PLATFORM_ERR_NO_MEMORY;
    }
    return PLATFORM_ERR_OK;
}
