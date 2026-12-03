#include "imu_uart_port.h"
#include "wt_imu_adaption.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t now_ms;
static imu_uart_chunk_t rx;
static unsigned sent;
static const uint8_t commands[][5] = {
    {0xFF, 0xAA, 0x69, 0x88, 0xB5},
    {0xFF, 0xAA, 0x48, 0x01, 0x00},
    {0xFF, 0xAA, 0x00, 0x00, 0x00},
    {0xFF, 0xAA, 0x27, 0x48, 0x00},
};

platform_err_t imu_uart_start(void) { return PLATFORM_ERR_OK; }
platform_err_t imu_uart_recover(void) { return PLATFORM_ERR_OK; }
uint32_t imu_uart_now_ms(void) { return now_ms; }

platform_err_t imu_uart_write(const uint8_t *data, uint16_t size)
{
    assert(size == 5U && sent < 4U && memcmp(data, commands[sent], size) == 0);
    ++sent;
    return PLATFORM_ERR_OK;
}

bool imu_uart_take(imu_uart_chunk_t *out)
{
    if (rx.size == 0U) return false;
    *out = rx;
    rx.size = 0U;
    return true;
}

static void send_frame(uint8_t type, uint8_t first_data, bool valid_checksum)
{
    const uint8_t checksum = (uint8_t)(0x55U + type + first_data);
    rx = (imu_uart_chunk_t){.bytes = {0x55, type, first_data, 0, 0, 0, 0, 0, 0, 0,
                                    (uint8_t)(checksum + (valid_checksum ? 0U : 1U))},
                            .size = 11U, .received_ms = now_ms};
}

static void poll_after(uint32_t wait_ms)
{
    now_ms += wait_ms;
    assert(bsp_imu_poll() == PLATFORM_ERR_OK);
}

static void request_readback(void)
{
    sent = 0U;
    send_frame(0x53U, 0U, true);
    poll_after(0U);
    assert(bsp_imu_start_yaw_calibration() == PLATFORM_ERR_OK);
    assert(bsp_imu_start_yaw_calibration() == PLATFORM_ERR_BUSY);
    poll_after(0U);
    poll_after(199U);
    assert(sent == 1U);
    poll_after(1U);
    poll_after(499U);
    assert(sent == 2U);
    poll_after(1U);
    poll_after(19999U);
    assert(sent == 3U);
    send_frame(0x5FU, 0U, true);
    poll_after(1U);
    assert(sent == 4U && bsp_imu_yaw_calibration_result() == PLATFORM_ERR_BUSY);
}

int main(void)
{
    assert(bsp_imu_start_yaw_calibration() == PLATFORM_ERR_NOT_INITIALIZED);
    assert(bsp_imu_init() == PLATFORM_ERR_OK);
    request_readback();
    send_frame(0x5FU, 0U, false);
    poll_after(1U);
    assert(bsp_imu_yaw_calibration_result() == PLATFORM_ERR_BUSY);
    send_frame(0x5FU, 0U, true);
    poll_after(1U);
    assert(bsp_imu_yaw_calibration_result() == PLATFORM_ERR_OK);

    request_readback();
    send_frame(0x5FU, 1U, true);
    poll_after(1U);
    assert(bsp_imu_yaw_calibration_result() == PLATFORM_ERR_FAIL);

    request_readback();
    poll_after(1000U);
    assert(sent == 4U && bsp_imu_yaw_calibration_result() == PLATFORM_ERR_TIMEOUT);
    puts("PASS IMU calibration: command timing, valid readback, nonzero status, checksum, timeout");
    return 0;
}
