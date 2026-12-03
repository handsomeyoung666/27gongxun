#ifndef BSP_STS3032_H
#define BSP_STS3032_H

#include "platform_error.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t position;
    int16_t speed;
    int16_t load;
    uint8_t voltage;
    uint8_t temperature;
    uint8_t moving;
    uint8_t error;
    uint8_t torque; /* 0x28实际扭矩使能，非软件意图 */
} bsp_sts3032_state_t;

typedef enum {
    STS3032_PHASE_NONE = 0,
    STS3032_PHASE_PARAM,
    STS3032_PHASE_LOCK,
    STS3032_PHASE_TX_ENABLE,
    STS3032_PHASE_TX,
    STS3032_PHASE_RX_ENABLE,
    STS3032_PHASE_SYNC,
    STS3032_PHASE_HEADER,
    STS3032_PHASE_PAYLOAD,
    STS3032_PHASE_CHECKSUM,
    STS3032_PHASE_LENGTH,
    STS3032_PHASE_DEVICE,
    STS3032_PHASE_COMPLETE
} bsp_sts3032_phase_t;

/** 最后一次已取得锁的BSP操作诊断；争锁失败不覆盖正在执行的操作。 */
typedef struct {
    platform_err_t err;
    uint8_t id;
    bsp_sts3032_phase_t phase;
    uint8_t response_valid; /* 正确ID/长度边界/校验的应答，不以器件error为0为前提 */
    uint8_t device_error;   /* 正确状态包的ERROR字节，valid=0时不能解释该字段 */
    uint8_t instruction, address, rx_bytes; /* address=255表示PING等无寄存器地址 */
    uint32_t hal_error;     /* 清除硬件错误前保存HAL ErrorCode，含ORE等 */
    uint8_t read_retries;   /* 本复合操作仅允许一次只读超时重读；写入永不重发 */
    platform_err_t retry_error;
    bsp_sts3032_phase_t retry_phase;
    uint32_t retry_hal_error;
    uint8_t retry_address, retry_rx_bytes;
} bsp_sts3032_diag_t;

/** 原始只读设置：phase bit2决定速度单位，bit3决定speed0的语义。 */
typedef struct {
    uint8_t firmware_major, firmware_minor;
    uint8_t reply_level, phase, mode;
    uint8_t voltage_max_raw, voltage_min_raw;
    uint16_t goal_position;
} bsp_sts3032_settings_t;

/* 在一个串口锁内只读设置并返回本次诊断；全部成功才提交settings，绝不写EEPROM。 */
platform_err_t bsp_sts3032_read_settings_diag(uint8_t id,
    bsp_sts3032_settings_t *settings, bsp_sts3032_diag_t *diag);

typedef enum {
    STS3032_QUERY_PING = 0,
    STS3032_QUERY_POS,
    STS3032_QUERY_STATE
} bsp_sts3032_query_t;

/** 原子查询及其独立诊断，复制diag后才释放串口锁。
 * diag必须非NULL；PING允许state=NULL且不修改state，POS/STATE须提供state。
 * POS仅position有意义；失败不修改state，diag仍描述本次调用而非后续事务。
 * 未初始化/争锁失败返回LOCK阶段、response_valid=0；非法输入返回PARAM阶段。
 */
platform_err_t bsp_sts3032_query(uint8_t id, bsp_sts3032_query_t kind,
    bsp_sts3032_state_t *state, bsp_sts3032_diag_t *diag);

/* 线程安全快照；失败不修改输出。不发送串口指令。 */
platform_err_t bsp_sts3032_get_diag(bsp_sts3032_diag_t *out);

/* 初始化仅创建串行互斥资源，不控制扭矩、位置或EEPROM；ID仅0..253。 */
platform_err_t bsp_sts3032_init(void);
platform_err_t bsp_sts3032_ping(uint8_t id);

/* 读取位置和反馈状态。 */
platform_err_t bsp_sts3032_read_position(uint8_t id, uint16_t *position);
platform_err_t bsp_sts3032_read_state(uint8_t id, bsp_sts3032_state_t *state);

/* STS 位置模式写入目标位置、时间和速度。time_ms 写入 0x2C/0x2D。
 * 完成需检查反馈，speed 为零时的含义由舵机固件和相位设置决定。
 */
platform_err_t bsp_sts3032_move(uint8_t id, uint16_t position,
                                uint16_t time_ms, uint16_t speed);

/* 原子返回运动/扭矩/保持操作的本次诊断；diag必须非NULL，不自动重试。 */
platform_err_t bsp_sts3032_move_diag(uint8_t id, uint16_t position, uint16_t time_ms,
    uint16_t speed, bsp_sts3032_diag_t *diag);
platform_err_t bsp_sts3032_set_torque_diag(uint8_t id, uint8_t enabled,
    bsp_sts3032_diag_t *diag);
platform_err_t bsp_sts3032_stop_diag(uint8_t id, bsp_sts3032_diag_t *diag);

/* 扭矩控制、运行期扭矩上限和保持当前位置停止。 */
platform_err_t bsp_sts3032_set_torque(uint8_t id, uint8_t enabled);
platform_err_t bsp_sts3032_set_torque_limit(uint8_t id, uint16_t limit);
platform_err_t bsp_sts3032_set_torque_limit_diag(uint8_t id, uint16_t limit,
    bsp_sts3032_diag_t *diag);
platform_err_t bsp_sts3032_stop(uint8_t id);

#ifdef __cplusplus
}
#endif

#endif
