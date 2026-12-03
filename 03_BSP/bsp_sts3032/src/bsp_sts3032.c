#include "bsp_sts3032.h"
#include "sts3032_protocol.h"
#include "sts3032_uart_port.h"
#include "cmsis_os2.h"
#include <stdbool.h>
#include <string.h>

#define STS3032_DEFAULT_TIMEOUT_MS 20U
#define STS3032_MUTEX_TIMEOUT_MS   100U
#define STS3032_SYNC_MAX_BYTES     64U

/* USART1的TX/RX切换与整个复合操作共享此锁，不创建任何任务。 */
static osMutexId_t s_mutex;
static bsp_sts3032_diag_t s_diag;

static bool lock_bus(void)
{
    const uint32_t timeout = (osKernelGetTickFreq() * STS3032_MUTEX_TIMEOUT_MS + 999U) / 1000U;
    return osMutexAcquire(s_mutex, timeout) == osOK;
}

static platform_err_t begin(uint8_t id)
{
    if (s_mutex == NULL) return PLATFORM_ERR_NOT_INITIALIZED;
    if (!lock_bus()) return PLATFORM_ERR_BUSY;
    s_diag = (bsp_sts3032_diag_t){.id=id, .phase=STS3032_PHASE_NONE};
    if (id > STS3032_ID_MAX) {
        s_diag.err = PLATFORM_ERR_PARAM;
        s_diag.phase = STS3032_PHASE_PARAM;
        (void)osMutexRelease(s_mutex);
        return PLATFORM_ERR_PARAM;
    }
    return PLATFORM_ERR_OK;
}

static platform_err_t end(platform_err_t err)
{
    s_diag.err = err;
    (void)osMutexRelease(s_mutex);
    return err;
}

/** 本次调用的独立诊断；无法取得锁时不能借用别的事务的全局结果。 */
static platform_err_t begin_diag(uint8_t id, uint8_t params_valid, bsp_sts3032_diag_t *diag)
{
    if (diag == NULL) return PLATFORM_ERR_PARAM;
    *diag = (bsp_sts3032_diag_t){.id=id};
    if (id > STS3032_ID_MAX || !params_valid) {
        diag->err = PLATFORM_ERR_PARAM;
        diag->phase = STS3032_PHASE_PARAM;
        platform_err_t locked = begin(id);
        if (locked == PLATFORM_ERR_OK) {
            s_diag.phase = STS3032_PHASE_PARAM;
            (void)end(PLATFORM_ERR_PARAM);
        }
        return PLATFORM_ERR_PARAM;
    }
    platform_err_t err = begin(id);
    if (err != PLATFORM_ERR_OK) {
        diag->err = err;
        diag->phase = STS3032_PHASE_LOCK;
    }
    return err;
}

static platform_err_t end_diag(platform_err_t err, bsp_sts3032_diag_t *diag)
{
    s_diag.err = err;
    *diag = s_diag;
    return end(err);
}

/* 先保存传输诊断再停止DMA；下一次显式调用可以重新发起通信。 */
static platform_err_t recover(platform_err_t err)
{
    s_diag.hal_error = sts3032_uart_error();
    sts3032_uart_abort();
    return err;
}

static void transport_phase(void)
{
    switch (sts3032_uart_stage()) {
    case STS3032_UART_TX_ENABLE: s_diag.phase = STS3032_PHASE_TX_ENABLE; break;
    case STS3032_UART_RX_ARM:
    case STS3032_UART_RX_ENABLE: s_diag.phase = STS3032_PHASE_RX_ENABLE; break;
    case STS3032_UART_RX: s_diag.phase = STS3032_PHASE_SYNC; break;
    default: s_diag.phase = STS3032_PHASE_TX; break;
    }
}

static platform_err_t receive(uint8_t *out, uint16_t len, uint32_t start)
{
    uint16_t offset = 0U;
    while (offset < len) {
        if (HAL_GetTick() - start >= STS3032_DEFAULT_TIMEOUT_MS)
            return PLATFORM_ERR_TIMEOUT;
        uint16_t received = 0U;
        platform_err_t err = sts3032_uart_read(out + offset, (uint16_t)(len - offset), &received);
        s_diag.rx_bytes += (uint8_t)received;
        offset += received;
        if (err != PLATFORM_ERR_OK) return err;
        /* DMA在任务被抢占时持续接收；仅等待可用数据，不逐字节轮询UART寄存器。 */
        if (received == 0U) (void)osDelay(1U);
    }
    return PLATFORM_ERR_OK;
}

/** 调用方已经持锁；期望参数长度参与校验，不能把短/旧应答当本次成功。 */
static platform_err_t transact(const uint8_t *tx, uint8_t tx_len, uint8_t expected_id,
    uint8_t expected_params, uint8_t *rx, uint8_t *rx_len)
{
    s_diag.response_valid = 0U;
    s_diag.device_error = 0U;
    s_diag.instruction = tx[4];
    s_diag.address = tx[4] == STS3032_INST_PING ? 255U : tx[5];
    s_diag.rx_bytes = 0U;
    s_diag.hal_error = 0U;
    s_diag.phase = STS3032_PHASE_TX_ENABLE;
    platform_err_t err = sts3032_uart_start(tx, tx_len);
    if (err != PLATFORM_ERR_OK) { transport_phase(); return recover(err); }
    const uint32_t tx_start = HAL_GetTick();
    for (;;) {
        err = sts3032_uart_tx_status();
        if (err == PLATFORM_ERR_OK) break;
        if (err != PLATFORM_ERR_BUSY) { transport_phase(); return recover(err); }
        if (HAL_GetTick() - tx_start >= STS3032_DEFAULT_TIMEOUT_MS) {
            transport_phase();
            return recover(PLATFORM_ERR_TIMEOUT);
        }
        (void)osDelay(1U);
    }
    /* 真正UART TC中断已切换RX；接收DMA在任务再次运行前也能保存完整应答。 */

    /* 允许有限前导噪声及多余FF；统一20ms接收期限防止噪声无限延长阻塞。 */
    const uint32_t start = HAL_GetTick();
    s_diag.phase = STS3032_PHASE_SYNC;
    uint8_t count = 0U, byte = 0U;
    unsigned consumed;
    for (consumed = 0U; consumed < STS3032_SYNC_MAX_BYTES; ++consumed) {
        err = receive(&byte, 1U, start);
        if (err != PLATFORM_ERR_OK) return recover(err);
        if (byte == STS3032_HEADER_BYTE) {
            if (count < 2U) ++count;
        } else if (count == 2U) break;
        else count = 0U;
    }
    if (consumed == STS3032_SYNC_MAX_BYTES) return recover(PLATFORM_ERR_FAIL);
    rx[0] = rx[1] = STS3032_HEADER_BYTE;
    rx[2] = byte;
    s_diag.phase = STS3032_PHASE_HEADER;
    if (byte != expected_id) return recover(PLATFORM_ERR_FAIL);
    err = receive(&rx[3], 2U, start); /* LENGTH和ERROR */
    if (err != PLATFORM_ERR_OK) return recover(err);
    uint8_t length = rx[3];
    if (length < 2U || (size_t)length + 4U > STS3032_FRAME_MAX) {
        s_diag.phase = STS3032_PHASE_LENGTH;
        return recover(PLATFORM_ERR_FAIL);
    }
    s_diag.phase = STS3032_PHASE_PAYLOAD;
    err = receive(&rx[5], (uint16_t)(length - 1U), start);
    if (err != PLATFORM_ERR_OK) return recover(err);
    *rx_len = (uint8_t)(length + 4U);
    uint8_t error_code, param_len;
    s_diag.phase = STS3032_PHASE_CHECKSUM;
    if (sts3032_parse_status(rx, *rx_len, expected_id, &error_code, NULL, &param_len) != 0)
        return recover(PLATFORM_ERR_FAIL);
    s_diag.response_valid = 1U;
    s_diag.device_error = error_code;
    if (error_code != 0U) {
        s_diag.phase = STS3032_PHASE_DEVICE;
        return recover(PLATFORM_ERR_FAIL);
    }
    if (param_len != expected_params) {
        s_diag.phase = STS3032_PHASE_LENGTH;
        return recover(PLATFORM_ERR_FAIL);
    }
    s_diag.phase = STS3032_PHASE_COMPLETE;
    sts3032_uart_abort(); /* 成功也结束接收，下一事务不会复用旧缓冲。 */
    return PLATFORM_ERR_OK;
}

static platform_err_t read_register(uint8_t id, uint8_t address, uint8_t length, uint8_t *data)
{
    uint8_t tx[STS3032_FRAME_MAX], rx[STS3032_FRAME_MAX], rx_len;
    size_t tx_len = sts3032_make_read(id, address, length, tx, sizeof(tx));
    if (tx_len == 0U || data == NULL) { s_diag.phase = STS3032_PHASE_PARAM; return PLATFORM_ERR_PARAM; }
    platform_err_t err = transact(tx, (uint8_t)tx_len, id, length, rx, &rx_len);
    /* 每个持锁复合操作最多重读一个超时寄存器；不重发写入、不吞设备错误。
     * transact错误路径已清理接收并恢复RX，20ms后重读只读值无运动副作用。 */
    if (err == PLATFORM_ERR_TIMEOUT && s_diag.read_retries == 0U) {
        s_diag.read_retries = 1U;
        s_diag.retry_error = err;
        s_diag.retry_phase = s_diag.phase;
        s_diag.retry_hal_error = s_diag.hal_error;
        s_diag.retry_address = s_diag.address;
        s_diag.retry_rx_bytes = s_diag.rx_bytes;
        err = transact(tx, (uint8_t)tx_len, id, length, rx, &rx_len);
    }
    if (err != PLATFORM_ERR_OK) return err;
    memcpy(data, &rx[5], length);
    return PLATFORM_ERR_OK;
}

static platform_err_t write_register(uint8_t id, uint8_t address, const uint8_t *data, uint8_t length)
{
    uint8_t tx[STS3032_FRAME_MAX], rx[STS3032_FRAME_MAX], rx_len;
    size_t tx_len = sts3032_make_write(id, address, data, length, tx, sizeof(tx));
    if (tx_len == 0U) { s_diag.phase = STS3032_PHASE_PARAM; return PLATFORM_ERR_PARAM; }
    return transact(tx, (uint8_t)tx_len, id, 0U, rx, &rx_len);
}

platform_err_t bsp_sts3032_init(void)
{
    /* 仅由组合根串行调用；CubeMX拥有UART，初始化不发送或切换任何执行器信号。 */
    if (s_mutex != NULL) return PLATFORM_ERR_OK;
    s_mutex = osMutexNew(NULL);
    if (s_mutex == NULL) return PLATFORM_ERR_NO_RESOURCE;
    memset(&s_diag, 0, sizeof(s_diag));
    return PLATFORM_ERR_OK;
}

platform_err_t bsp_sts3032_get_diag(bsp_sts3032_diag_t *out)
{
    if (out == NULL) return PLATFORM_ERR_PARAM;
    if (s_mutex == NULL) return PLATFORM_ERR_NOT_INITIALIZED;
    if (!lock_bus()) return PLATFORM_ERR_BUSY;
    *out = s_diag;
    (void)osMutexRelease(s_mutex);
    return PLATFORM_ERR_OK;
}

static uint16_t little_word(const uint8_t *data)
{ return (uint16_t)data[0] | ((uint16_t)data[1] << 8); }

static int16_t signed_magnitude(uint16_t raw, unsigned sign_bit)
{
    uint16_t sign = (uint16_t)(1U << sign_bit);
    uint16_t magnitude = (uint16_t)(raw & (sign - 1U));
    return (raw & sign) ? (int16_t)-(int16_t)magnitude : (int16_t)magnitude;
}

/** 查询执行器已由外层取得锁；只提交全部成功的临时快照。 */
static platform_err_t query_locked(uint8_t id, bsp_sts3032_query_t kind, bsp_sts3032_state_t *state)
{
    if (kind == STS3032_QUERY_PING) {
        uint8_t tx[STS3032_FRAME_MAX], rx[STS3032_FRAME_MAX], rx_len;
        size_t tx_len = sts3032_make_ping(id, tx, sizeof(tx));
        return transact(tx, (uint8_t)tx_len, id, 0U, rx, &rx_len);
    }
    uint8_t data[8];
    bsp_sts3032_state_t sample = {0};
    uint8_t length = kind == STS3032_QUERY_POS ? 2U : (uint8_t)sizeof(data);
    platform_err_t err = read_register(id, STS3032_ADDR_STATUS, length, data);
    if (err != PLATFORM_ERR_OK) return err;
    sample.position = little_word(data);
    if (kind == STS3032_QUERY_POS) {
        *state = sample;
        return PLATFORM_ERR_OK;
    }
    /* 官方ftservo FTServo_Arduino/src/SMS_STS.cpp：速度bit15、负载bit10为符号位。 */
    sample.speed = signed_magnitude(little_word(&data[2]), 15U);
    sample.load = signed_magnitude(little_word(&data[4]), 10U);
    sample.voltage = data[6]; sample.temperature = data[7];
    err = read_register(id, STS3032_ADDR_MOVING, 1U, &sample.moving);
    if (err == PLATFORM_ERR_OK) err = read_register(id, STS3032_ADDR_ERROR, 1U, &sample.error);
    if (err == PLATFORM_ERR_OK) err = read_register(id, STS3032_ADDR_TORQUE, 1U, &sample.torque);
    if (err == PLATFORM_ERR_OK) *state = sample;
    return err;
}

platform_err_t bsp_sts3032_query(uint8_t id, bsp_sts3032_query_t kind,
    bsp_sts3032_state_t *state, bsp_sts3032_diag_t *diag)
{
    uint8_t valid = kind >= STS3032_QUERY_PING && kind <= STS3032_QUERY_STATE &&
        (kind == STS3032_QUERY_PING || state != NULL);
    platform_err_t err = begin_diag(id, valid, diag);
    if (err != PLATFORM_ERR_OK) return err;
    err = query_locked(id, kind, state);
    return end_diag(err, diag);
}

platform_err_t bsp_sts3032_ping(uint8_t id)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_query(id, STS3032_QUERY_PING, NULL, &diag);
}

platform_err_t bsp_sts3032_read_position(uint8_t id, uint16_t *position)
{
    bsp_sts3032_state_t sample;
    bsp_sts3032_diag_t diag;
    platform_err_t err = bsp_sts3032_query(id, STS3032_QUERY_POS, position != NULL ? &sample : NULL, &diag);
    if (err == PLATFORM_ERR_OK) *position = sample.position;
    return err;
}

platform_err_t bsp_sts3032_read_state(uint8_t id, bsp_sts3032_state_t *state)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_query(id, STS3032_QUERY_STATE, state, &diag);
}

platform_err_t bsp_sts3032_read_settings_diag(uint8_t id,
    bsp_sts3032_settings_t *settings, bsp_sts3032_diag_t *diag)
{
    platform_err_t err = begin_diag(id, settings != NULL, diag);
    if (err != PLATFORM_ERR_OK) return err;
    uint8_t data[19];
    bsp_sts3032_settings_t sample = {0};
    err = read_register(id, 0x00U, sizeof(data), data);
    if (err == PLATFORM_ERR_OK) {
        sample.firmware_major = data[0]; sample.firmware_minor = data[1];
        sample.reply_level = data[8]; sample.voltage_max_raw = data[14];
        sample.voltage_min_raw = data[15]; sample.phase = data[18];
        err = read_register(id, 0x21U, 1U, &sample.mode);
    }
    if (err == PLATFORM_ERR_OK) {
        err = read_register(id, 0x43U, 2U, data);
        if (err == PLATFORM_ERR_OK) sample.goal_position = little_word(data);
    }
    if (err == PLATFORM_ERR_OK) *settings = sample;
    return end_diag(err, diag);
}

platform_err_t bsp_sts3032_move_diag(uint8_t id, uint16_t position, uint16_t time_ms,
    uint16_t speed, bsp_sts3032_diag_t *diag)
{
    platform_err_t err = begin_diag(id, position <= STS3032_POSITION_MAX, diag);
    if (err != PLATFORM_ERR_OK) return err;
    /* STS位置模式从0x2A写位置、0x2C时间、0x2E速度，与26CTCC_rebuild_2实机验证实现保持完全一致。 */
    uint8_t data[6] = {(uint8_t)position, (uint8_t)(position >> 8),
        (uint8_t)time_ms, (uint8_t)(time_ms >> 8),
        (uint8_t)speed, (uint8_t)(speed >> 8)};
    err = write_register(id, STS3032_ADDR_POSITION, data, sizeof(data));
    return end_diag(err, diag);
}

platform_err_t bsp_sts3032_move(uint8_t id, uint16_t position, uint16_t time_ms, uint16_t speed)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_move_diag(id, position, time_ms, speed, &diag);
}

platform_err_t bsp_sts3032_set_torque_diag(uint8_t id, uint8_t enabled, bsp_sts3032_diag_t *diag)
{
    /* 禁止将校准值128等特殊命令送到扭矩寄存器。 */
    platform_err_t err = begin_diag(id, enabled <= 1U, diag);
    if (err != PLATFORM_ERR_OK) return err;
    err = write_register(id, STS3032_ADDR_TORQUE, &enabled, 1U);
    return end_diag(err, diag);
}

platform_err_t bsp_sts3032_set_torque(uint8_t id, uint8_t enabled)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_set_torque_diag(id, enabled, &diag);
}

platform_err_t bsp_sts3032_set_torque_limit_diag(uint8_t id, uint16_t limit, bsp_sts3032_diag_t *diag)
{
    platform_err_t err = begin_diag(id, limit <= STS3032_TORQUE_LIMIT_MAX, diag);
    if (err != PLATFORM_ERR_OK) return err;
    uint8_t data[2] = {(uint8_t)limit, (uint8_t)(limit >> 8)};
    err = write_register(id, STS3032_ADDR_TORQUE_LIMIT, data, sizeof(data));
    return end_diag(err, diag);
}

platform_err_t bsp_sts3032_set_torque_limit(uint8_t id, uint16_t limit)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_set_torque_limit_diag(id, limit, &diag);
}

platform_err_t bsp_sts3032_stop_diag(uint8_t id, bsp_sts3032_diag_t *diag)
{
    platform_err_t err = begin_diag(id, 1U, diag);
    if (err != PLATFORM_ERR_OK) return err;
    uint8_t data[2];
    err = read_register(id, STS3032_ADDR_STATUS, 2U, data);
    if (err == PLATFORM_ERR_OK && little_word(data) > STS3032_POSITION_MAX) {
        s_diag.phase = STS3032_PHASE_PARAM;
        err = PLATFORM_ERR_PARAM; /* 不把异常/多圈负位置当成合法夹爪保持目标。 */
    }
    if (err == PLATFORM_ERR_OK) err = write_register(id, STS3032_ADDR_POSITION, data, sizeof(data));
    return end_diag(err, diag); /* 返回最后一个事务诊断；不改变扭矩。 */
}

platform_err_t bsp_sts3032_stop(uint8_t id)
{
    bsp_sts3032_diag_t diag;
    return bsp_sts3032_stop_diag(id, &diag);
}
