/**
 * @file    zdt_motor.h
 * @brief   ZDT_X42S 单电机对象 / 多电机总线对象抽象（纯逻辑、平台无关）
 *
 */

#ifndef ZDT_MOTOR_H
#define ZDT_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#include "zdt_cmd.h"

#define ZDT_GROUP_MAX   10U  /* 一条总线最多绑定的电机对象数，当前底盘实际使用 4 台 */

typedef struct zdt_motor zdt_motor_t;
typedef struct zdt_group zdt_group_t;

/**
 * @brief 单电机物理帧发送函数类型
 * @param motor 电机对象
 * @param frame 待发送协议帧
 * @param size  帧长度，单位 byte
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
typedef zdt_status_t (*zdt_send_fn_t)(zdt_motor_t *motor,
                                      const uint8_t *frame,
                                      uint16_t size);

/**
 * @brief 总线级发送函数类型
 * @note  用于发送 X42S 00 AA 多电机整帧，也保留发送 00 FF 66 6B 的能力。
 */
typedef zdt_status_t (*zdt_grp_send_fn_t)(const uint8_t *frame,
                                          uint16_t size);

/** 单个 ZDT 电机的软件对象。 */
struct zdt_motor {
    uint8_t   is_inited;       /* 是否已实例化 */
    uint8_t   is_enabled;      /* 是否已使能 */
    uint8_t   addr;            /* 电机地址 */
    zdt_dir_t dir;             /* 默认正方向 */
    int16_t   speed_x10;       /* 有符号速度，与 dir 反向时为负 */
    uint8_t   accel;           /* 加速度档 */
    int64_t   position_raw;    /* 返回的实时位置原始值 */
    uint16_t  encoder_raw;     /* 返回的单圈绝对编码器原始值 (0..65535) */
    zdt_send_fn_t pf_send;     /* 单机发送接口 */
};

/** 一条 ZDT 多机总线的软件对象。 */
struct zdt_group {
    uint8_t      is_inited;                   /* 是否已实例化 */
    uint8_t      count;                       /* 已绑定电机数量 */
    zdt_motor_t *motors[ZDT_GROUP_MAX];       /* 已挂载电机指针表 */
    zdt_grp_send_fn_t pf_send;                /* 多电机广播发送接口 */
};

/**
 * @brief 初始化一个 ZDT 电机对象
 * @param motor       电机对象
 * @param addr        ZDT 地址，必须非 0
 * @param dir         默认正方向
 * @param pf_send     单机发送接口
 * @retval ZDT_OK / ZDT_ERR_PARAM
 */
zdt_status_t zdt_motor_inst(zdt_motor_t *motor,
                            uint8_t addr,
                            zdt_dir_t dir,
                            zdt_send_fn_t pf_send);

/** @brief 构建并发送单机使能命令 0xF3。 */
zdt_status_t zdt_motor_enable(zdt_motor_t *motor);

/** @brief 构建并发送单机失能命令 0xF3。 */
zdt_status_t zdt_motor_disable(zdt_motor_t *motor);

/**
 * @brief 仅校验并保存目标速度，不发送串口
 * @param speed_x10 有符号目标速度，1 LSB=0.1 RPM；正负号表示底盘逻辑方向
 * @param accel     加速度档位
 */
zdt_status_t zdt_motor_set_speed(zdt_motor_t *motor,
                                 int16_t speed_x10,
                                 uint8_t accel);

/**
 * @brief 单机立即速度控制：0xF6，sync=0
 * @param speed_x10 1 LSB=0.1 RPM
 */
zdt_status_t zdt_motor_run_speed(zdt_motor_t *motor,
                                 int16_t speed_x10,
                                 uint8_t accel);

/**
 * @brief 单机同步缓存速度控制：0xF6，sync=1
 * @param speed_x10 1 LSB=0.1 RPM
 * @note  本函数成功仅表示该电机已收到/提交一条缓存命令；所有电机缓存完成后仍需 zdt_group_sync()。
 */
zdt_status_t zdt_motor_run_speed_buffered(zdt_motor_t *motor,
                                          int16_t speed_x10,
                                          uint8_t accel);

/**
 * @brief 单机位置模式控制 0xFD
 * @param mode    位置模式
 * @param pulse   有符号目标位置量；正负号通过安装方向转换为协议方向
 * @param rpm_x10 位置运动速度，1 LSB=0.1 RPM
 * @param accel   加速度档位
 */
zdt_status_t zdt_motor_run_pos(zdt_motor_t *motor,
                               zdt_pos_mode_t mode,
                               int32_t pulse,
                               uint16_t rpm_x10,
                               uint8_t accel);

/** @brief 触发单机回零 0x9A。 */
zdt_status_t zdt_motor_home(zdt_motor_t *motor,
                            zdt_home_mode_t mode);

/** @brief 发送 0x36，主动读取单个电机实时位置。 */
zdt_status_t zdt_motor_read_pos(zdt_motor_t *motor);

/** @brief 发送 0x31，主动读取单个电机单圈绝对编码器值。 */
zdt_status_t zdt_motor_request_encoder(zdt_motor_t *motor);

/** @brief 发送 0x3A，主动读取单个电机状态标志。 */
zdt_status_t zdt_motor_request_flags(zdt_motor_t *motor);

/**
 * @brief 解析逻辑返回帧
 * @param motor 电机对象
 * @param data  完整逻辑返回帧
 * @param len   逻辑帧长度
 * @param out  解析结果
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR
 * @note  若解析到 0x36，会同时更新 motor->position_raw，并按安装方向统一正负号。
 */
zdt_status_t zdt_motor_parse(zdt_motor_t *motor,
                             const uint8_t *data,
                             uint16_t len,
                             zdt_rx_t *out);

/**
 * @brief 初始化一条多机总线对象
 * @param group   总线对象
 * @param pf_send 总线级发送接口
 */
zdt_status_t zdt_group_inst(zdt_group_t *group,
                            zdt_grp_send_fn_t pf_send);

/**
 * @brief 把一个电机对象绑定到总线槽位
 * @param slot 逻辑槽位，当前底盘约定 0/1/2/3 = LB/LF/RF/RB
 */
zdt_status_t zdt_group_bind(zdt_group_t *group,
                            uint16_t slot,
                            zdt_motor_t *motor);

/**
 * @brief 使用 X42S 0xAA 多电机命令一次下发整组速度
 * @param group     总线对象
 * @param speed_x10 按逻辑槽位排列的有符号速度数组，1 LSB=0.1 RPM
 * @param n         电机数量
 * @param accel     本组电机共用的 FW_Emm 加速度档位
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / ZDT_ERR_RES / 发送接口错误
 *
 */
zdt_status_t zdt_group_run_speed_x10(zdt_group_t *group,
                                     const int16_t *speed_x10,
                                     uint8_t n,
                                     uint8_t accel);

/**
 * @brief 广播触发所有已缓存的传统同步动作
 * @note  最终发送：00 FF 66 6B。X42S 00 AA 四轮速度路径默认不调用本接口。
 */
zdt_status_t zdt_group_sync(zdt_group_t *group);

/** @brief 立即停止 FE；成功仅表示物理发送完成，业务 ACK 由上层跟踪。 */
zdt_status_t zdt_motor_stop_now(zdt_motor_t *motor);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_MOTOR_H */
