/**
 * @file
 * @brief 拼接串口接收块并保存底盘所需的 IMU 测量值
 */
#include "wt_imu_adaption.h"

#include <stddef.h>
#include "imu_uart_port.h"
#include "wt_imu.h"

/* 每次轮询最多处理四块 避免连续串口流拖长底盘周期 */
#define IMU_POLL_CHUNK_LIMIT 4U
#define IMU_CAL_REPLY_TIMEOUT_MS 1000U

static bool initialized;
static wt_imu_parser_t parser;
static bsp_imu_state_t state;
static uint32_t previous_generation;
static uint32_t previous_rx_ms;

/* 沿用工程一的启动配置 仅在未收到有效航向时发送一次 */
static const uint8_t startup_commands[][5] = {
    {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U}, /* 解锁配置 */
    {0xFFU, 0xAAU, 0x02U, 0x0EU, 0x00U}, /* 输出加速度 角速度和角度 */
    {0xFFU, 0xAAU, 0x03U, 0x07U, 0x00U}, /* 启用二十赫兹输出 */
    {0xFFU, 0xAAU, 0x00U, 0x00U, 0x00U}, /* 保存配置 */
    {0xFFU, 0xAAU, 0x52U}                /* 兼容 WT61 角度指令 */
};
static uint32_t startup_command_ms;
static size_t startup_command_index;

/* 每项的等待时间从上一条指令发出后计算。 */
static const struct {
    uint32_t wait_ms;
    uint8_t bytes[5];
} calibration_commands[] = {
    {0U,     {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U}}, /* 解锁 */
    {200U,   {0xFFU, 0xAAU, 0x48U, 0x01U, 0x00U}}, /* 自动获取零偏 */
    {500U,   {0xFFU, 0xAAU, 0x00U, 0x00U, 0x00U}}, /* 保存 */
    {20000U, {0xFFU, 0xAAU, 0x27U, 0x48U, 0x00U}}  /* 回读 0x48 */
};
#define IMU_CAL_COMMAND_COUNT (sizeof(calibration_commands) / sizeof(calibration_commands[0]))
static size_t calibration_command_index;
static uint32_t calibration_command_ms;
static platform_err_t calibration_result = PLATFORM_ERR_NOT_INITIALIZED;

/**
 * @brief 将一个接收块交给流式解析器并独立更新两种样本
 * @param chunk 当前接收块及其时间信息
 */
static void parse_chunk(const imu_uart_chunk_t *chunk)
{
    if (chunk->generation != previous_generation ||
        chunk->received_ms - previous_rx_ms >= CFG_IMU_FEEDBACK_TIMEOUT_MS) {
        /* 丢包或长时间断流后从新帧头开始解析 */
        parser.size = 0U;
    }
    previous_generation = chunk->generation;
    previous_rx_ms = chunk->received_ms;

    for (uint16_t i = 0U; i < chunk->size; ++i) {
        float value;
        switch (wt_imu_push_byte(&parser, chunk->bytes[i], &value)) {
        case WT_IMU_YAW:
            state.yaw_deg = value;
            state.yaw_ms = chunk->received_ms;
            ++state.yaw_sequence;
            state.yaw_valid = true;
            break;
        case WT_IMU_GYRO_Z:
            state.gyro_z_dps = value;
            state.gyro_z_ms = chunk->received_ms;
            ++state.gyro_z_sequence;
            state.gyro_z_valid = true;
            break;
        case WT_IMU_REGISTER_REPLY:
            if (calibration_result == PLATFORM_ERR_BUSY &&
                calibration_command_index == IMU_CAL_COMMAND_COUNT &&
                chunk->received_ms - calibration_command_ms < IMU_CAL_REPLY_TIMEOUT_MS) {
                /* 0x5F 回包的前两个数据字节为本次查询的 0x48 值。 */
                calibration_result = parser.frame[2] == 0U && parser.frame[3] == 0U
                    ? PLATFORM_ERR_OK : PLATFORM_ERR_FAIL;
            }
            break;
        default:
            break;
        }
    }
}

/**
 * @brief 缺少航向时按间隔发送启动配置 每轮最多发一条
 * @param now 当前毫秒数
 * @return 本轮配置命令发送结果
 */
static platform_err_t configure_output(uint32_t now)
{
    const size_t count = sizeof startup_commands / sizeof startup_commands[0];
    if (startup_command_index == count) {
        return PLATFORM_ERR_OK;
    }

    const bool waiting = startup_command_index == 0U;
    if (waiting && state.yaw_valid && now - state.yaw_ms < CFG_IMU_STARTUP_WAIT_MS) {
        startup_command_index = count;
        return PLATFORM_ERR_OK;
    }
    const uint32_t interval = waiting ? CFG_IMU_STARTUP_WAIT_MS : CFG_IMU_CONFIG_GAP_MS;
    if (now - startup_command_ms < interval) {
        return PLATFORM_ERR_OK;
    }

    const uint16_t size = startup_command_index + 1U == count ? 3U : sizeof startup_commands[0];
    const platform_err_t err = imu_uart_write(startup_commands[startup_command_index], size);
    startup_command_ms = imu_uart_now_ms();
    startup_command_index = err == PLATFORM_ERR_OK ? startup_command_index + 1U : count;
    return err;
}

platform_err_t bsp_imu_start_yaw_calibration(void)
{
    const uint32_t now = imu_uart_now_ms();
    if (calibration_result == PLATFORM_ERR_BUSY) return PLATFORM_ERR_BUSY;
    if (!initialized || !state.yaw_valid || now - state.yaw_ms >= CFG_IMU_FEEDBACK_TIMEOUT_MS) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    if (startup_command_index < sizeof(startup_commands) / sizeof(startup_commands[0])) {
        return PLATFORM_ERR_BUSY;
    }
    calibration_command_index = 0U;
    calibration_command_ms = now;
    calibration_result = PLATFORM_ERR_BUSY;
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_imu_yaw_calibration_result(void)
{
    return calibration_result;
}

/** @brief 按指令间隔推进校准 并为寄存器回读设置时限 */
static void poll_calibration(uint32_t now)
{
    const uint32_t elapsed = now - calibration_command_ms;
    const size_t index = calibration_command_index;
    if (index == IMU_CAL_COMMAND_COUNT) {
        if (elapsed >= IMU_CAL_REPLY_TIMEOUT_MS) calibration_result = PLATFORM_ERR_TIMEOUT;
        return;
    }
    if (elapsed < calibration_commands[index].wait_ms) return;
    const platform_err_t err = imu_uart_write(calibration_commands[index].bytes,
                                              sizeof(calibration_commands[index].bytes));
    if (err != PLATFORM_ERR_OK) {
        calibration_result = err == PLATFORM_ERR_BUSY ? PLATFORM_ERR_FAIL : err;
        return;
    }
    ++calibration_command_index;
    /* 按发送前时刻匹配寄存器回包 传感器可能在发送函数返回前开始应答。 */
    calibration_command_ms = calibration_command_index == IMU_CAL_COMMAND_COUNT ? now : imu_uart_now_ms();
}

platform_err_t bsp_imu_init(void)
{
    if (initialized) {
        return PLATFORM_ERR_OK;
    }
    const platform_err_t err = imu_uart_start();
    initialized = err == PLATFORM_ERR_OK;
    if (initialized) {
        startup_command_ms = imu_uart_now_ms();
    }
    return err;
}

platform_err_t bsp_imu_poll(void)
{
    if (!initialized) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }
    const platform_err_t err = imu_uart_recover();
    if (err != PLATFORM_ERR_OK) {
        if (calibration_result == PLATFORM_ERR_BUSY) {
            calibration_result = err == PLATFORM_ERR_BUSY ? PLATFORM_ERR_FAIL : err;
        }
        return err;
    }
    for (uint8_t i = 0U; i < IMU_POLL_CHUNK_LIMIT; ++i) {
        imu_uart_chunk_t chunk;
        if (!imu_uart_take(&chunk)) {
            break;
        }
        parse_chunk(&chunk);
    }
    const uint32_t now = imu_uart_now_ms();
    if (calibration_result == PLATFORM_ERR_BUSY) {
        poll_calibration(now);
    }
    return configure_output(now);
}

platform_err_t bsp_imu_get_state(bsp_imu_state_t *out)
{
    if (out == NULL) {
        return PLATFORM_ERR_PARAM;
    }
    if (!initialized) {
        return PLATFORM_ERR_NOT_INITIALIZED;
    }

    const uint32_t now = imu_uart_now_ms();
    if (now - state.yaw_ms >= CFG_IMU_FEEDBACK_TIMEOUT_MS) {
        state.yaw_valid = false;
    }
    if (now - state.gyro_z_ms >= CFG_IMU_FEEDBACK_TIMEOUT_MS) {
        state.gyro_z_valid = false;
    }
    *out = state;
    return PLATFORM_ERR_OK;
}
