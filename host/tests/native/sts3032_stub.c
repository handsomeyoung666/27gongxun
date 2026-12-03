#include "bsp_sts3032.h"

static bsp_sts3032_state_t servo;

platform_err_t bsp_sts3032_read_state(uint8_t id, bsp_sts3032_state_t *out)
{
    (void)id;
    *out = servo;
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_sts3032_set_torque(uint8_t id, uint8_t enable)
{
    (void)id;
    servo.torque = enable;
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_sts3032_move(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed)
{
    (void)id;
    (void)time_ms;
    (void)speed;
    servo.position = position;
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_sts3032_stop(uint8_t id)
{
    (void)id;
    return PLATFORM_ERR_OK;
}
