/**
 * @file    zdt_cmd.h
 * @brief   ZDT_X42S（FW_Emm）协议组帧与返回帧解析
 *
 */

#ifndef ZDT_CMD_H
#define ZDT_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>


#define ZDT_RPM_X10_MAX         3000U    /* S_Vel_IS=Enable：最大 300.0 RPM */
#define ZDT_ACCEL_MAX           0xFFU    /* FW_Emm 加速度档位上限 255 */
#define ZDT_FRAME_MAX           36U      /* 单条普通命令/返回帧缓存上限 */
#define ZDT_MULTI_FRAME_MAX     128U     /* X42S 00 AA 多电机整帧缓存上限 */
#define ZDT_ADDR_BROADCAST      0x00U    /* 广播地址；普通单机组帧接口拒绝使用 */

#define ZDT_CODE_ENCODER        0x31U    /* 线性化校准后的单圈绝对编码器值 (5.5.7) */
#define ZDT_CODE_POS_RPT        0x36U    /* 实时位置 */
#define ZDT_CODE_FLAGS          0x3AU    /* 电机状态标志 (5.5.15) */

/* 0x3A 电机状态标志位定义 (手册 5.5.15) */
#define ZDT_FLAG_ENABLE         (1U << 0) /* bit0: Ens_TF 使能状态 (0未使能, 1已使能) */
#define ZDT_FLAG_REACHED        (1U << 1) /* bit1: Prf_TF 位置到达 (0未到达, 1已到达) */
#define ZDT_FLAG_STALL          (1U << 2) /* bit2: Cgi_TF 堵转标志 (0未触发, 1已触发) */
#define ZDT_FLAG_PROTECT        (1U << 3) /* bit3: Cgp_TF 堵转保护标志 (0未触发, 1已触发) */
#define ZDT_FLAG_LIMIT_L        (1U << 4) /* bit4: Esi_LF 左限位 */
#define ZDT_FLAG_LIMIT_R        (1U << 5) /* bit5: Esi_RF 右限位 */
#define ZDT_FLAG_PWRLOSS        (1U << 7) /* bit7: Oac_TF 掉电标志 */

/* 状态码：OK==0 便于 Adapter/Wrapper 逐层映射 */
typedef enum {
    ZDT_OK        = 0,    /* 成功 */
    ZDT_ERR       = 1,    /* 通用错误 / 无法识别返回帧 */
    ZDT_ERR_PARAM = 2,    /* 参数非法 */
    ZDT_ERR_INIT  = 3,    /* 对象未初始化 */
    ZDT_ERR_RES   = 4,    /* 资源不可用：缓存不足、队列/串口忙等 */
} zdt_status_t;

/* 方向字节与协议保持一致 */
typedef enum {
    ZDT_DIR_CW  = 0U,     /* 顺时针 */
    ZDT_DIR_CCW = 1U,     /* 逆时针 */
} zdt_dir_t;

/* 位置模式（0xFD 数据区） */
typedef enum {
    ZDT_POS_REL_LAST = 0x00U,   /* 相对位置 */
    ZDT_POS_ABS      = 0x01U,   /* 绝对位置 */
    ZDT_POS_REL_NOW  = 0x02U,   /* 相对当前位置 */
} zdt_pos_mode_t;

/* 回零模式 */
typedef enum {
    ZDT_HOME_NEAREST = 0x00U,   /* 单圈就近 */
    ZDT_HOME_DIR     = 0x01U,   /* 单圈方向 */
    ZDT_HOME_COLLIDE = 0x02U,   /* 多圈无限位碰撞 */
    ZDT_HOME_LIMIT   = 0x03U,   /* 多圈有限位 */
    ZDT_HOME_ABS     = 0x04U,   /* 多圈绝对零点 */
    ZDT_HOME_PWRLOSS = 0x05U,   /* 掉电位置 */
} zdt_home_mode_t;

/* 速度模式参数 sync 由具体组帧接口决定 */
typedef struct {
    zdt_dir_t dir;        /* 协议方向：CW / CCW */
    uint16_t  rpm_x10;    /* 协议速度值，1 LSB=0.1 RPM */
    uint8_t   accel;      /* 加速度档位，0 表示不使用曲线加减速 */
} zdt_speed_t;

/* 位置模式参数 */
typedef struct {
    zdt_dir_t      dir;      /* 协议方向 */
    uint16_t       rpm_x10;  /* 运动速度，1 LSB=0.1 RPM */
    uint8_t        accel;    /* 加速度档位 */
    uint32_t       pulse;    /* 目标位置量绝对值 */
    zdt_pos_mode_t mode;     /* 相对/绝对位置模式 */
} zdt_pos_t;

/* 多电机命令拼帧器 */
typedef struct {
    uint8_t  *buf;   /* 外部缓存 */
    uint16_t  cap;   /* 缓存容量 */
    uint16_t  len;   /* 当前已写入长度 */
} zdt_multi_t;

/* 返回帧类型。 */
typedef enum {
    ZDT_RX_NONE = 0,      /* 无法识别 / 校验失败 */
    ZDT_RX_POS,           /* 0x36 实时位置 */
    ZDT_RX_ACK,           /* 02：命令接收正确 */
    ZDT_RX_HOME_IDLE,     /* 12：触发回零时当前已处于零点/限位，电机不动 */
    ZDT_RX_LIMIT_IDLE,    /* 22：触发回零时左/右限位已触发，电机不动 */
    ZDT_RX_PARAM_ERR,     /* E2：条件不满足 / 触发保护 */
    ZDT_RX_FMT_ERR,       /* EE：命令格式错误 */
    ZDT_RX_DONE,          /* 9F：位置/回零等动作完成 */
    ZDT_RX_ENCODER,       /* 0x31 线性化校准后的编码器值 (0..65535) */
    ZDT_RX_FLAGS,         /* 0x3A 电机状态标志 */
} zdt_rx_kind_t;

/* 返回帧解析结果。 */
typedef struct {
    zdt_rx_kind_t kind;          /* 返回帧类别 */
    uint8_t       addr;          /* 来源电机地址 */
    uint8_t       code;          /* 功能码 */
    int64_t       position_raw;  /* kind==ZDT_RX_POS 时有效：有符号位置计数 */
    uint16_t      encoder_raw;   /* kind==ZDT_RX_ENCODER 时有效：0..65535 */
    uint8_t       flags;         /* kind==ZDT_RX_FLAGS 时有效：3A 状态标志 */
} zdt_rx_t;

/**
 * @brief 构建使能/失能帧（0xF3，sync=0，立即执行）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址
 * @param on   true=使能，false=失能
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_enable(uint8_t *buf, uint16_t cap, uint8_t addr,
                            bool on, uint16_t *len);

/**
 * @brief 构建单机速度帧（0xF6，sync=0，立即执行）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param spd  速度参数，其中 rpm_x10 的单位为 0.1 RPM
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_speed(uint8_t *buf, uint16_t cap, uint8_t addr,
                           const zdt_speed_t *spd, uint16_t *len);

/**
 * @brief 构建同步缓存速度帧（0xF6，sync=1）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param spd  速度参数，其中 rpm_x10 的单位为 0.1 RPM
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note 发送后电机只缓存目标，不启动；所有目标电机缓存完成后必须调用 zdt_cmd_sync_all()。
 */
zdt_status_t zdt_cmd_speed_buffered(uint8_t *buf, uint16_t cap, uint8_t addr,
                                    const zdt_speed_t *spd, uint16_t *len);

/**
 * @brief 构建广播多机同步触发帧：00 FF 66 6B
 * @param buf 输出缓存
 * @param cap 缓存容量，至少 4 byte
 * @param len 输出帧长度，成功时固定为 4
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note 本接口只负责构建最后的同步触发帧；各电机目标应先通过 sync=1 命令写入缓存。
 */
zdt_status_t zdt_cmd_sync_all(uint8_t *buf, uint16_t cap, uint16_t *len);

/**
 * @brief 构建位置模式帧（0xFD，当前单机接口 sync=0）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param pos  位置模式参数
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note S_Vel_IS 同样作用于位置模式中的速度字段，因此 pos->rpm_x10 的单位也是 0.1 RPM。
 */
zdt_status_t zdt_cmd_pos(uint8_t *buf, uint16_t cap, uint8_t addr,
                         const zdt_pos_t *pos, uint16_t *len);

/**
 * @brief 构建触发回零帧（0x9A，sync=0，立即执行）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param mode 回零模式
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_home(uint8_t *buf, uint16_t cap, uint8_t addr,
                          zdt_home_mode_t mode, uint16_t *len);

/**
 * @brief 保留原工程定时上报接口（0x11），当前四轮共享 RX 不启用
 * @param buf       输出缓存
 * @param cap       缓存容量
 * @param addr      电机地址
 * @param period_ms 定时上报周期，单位 ms；具体语义以驱动器协议为准
 * @param len       输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_cmd_report(uint8_t *buf, uint16_t cap, uint8_t addr,
                            uint16_t period_ms, uint16_t *len);

/**
 * @brief 构建读取实时位置帧（0x36）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note 成功时帧格式为：addr 36 6B。
 */
zdt_status_t zdt_cmd_read_pos(uint8_t *buf, uint16_t cap, uint8_t addr,
                              uint16_t *len);

/**
 * @brief 构建读取线性化校准编码器值帧（0x31，无数据区）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note 成功时帧格式为：addr 31 6B。
 */
zdt_status_t zdt_cmd_read_encoder(uint8_t *buf, uint16_t cap, uint8_t addr,
                                  uint16_t *len);

/**
 * @brief 构建读取电机状态标志帧（0x3A，无数据区）
 * @param buf  输出缓存
 * @param cap  缓存容量
 * @param addr 电机地址，必须为 1~255
 * @param len  输出帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 * @note 成功时帧格式为：addr 3A 6B。
 */
zdt_status_t zdt_cmd_read_flags(uint8_t *buf, uint16_t cap, uint8_t addr,
                                uint16_t *len);

/**
 * @brief 初始化 X42S 0xAA 多电机拼帧器
 * @param mb  拼帧器对象
 * @param buf 调用方提供的整帧缓存
 * @param cap 缓存容量，至少 5 byte
 * @retval ZDT_OK / ZDT_ERR_PARAM
 */
zdt_status_t zdt_multi_init(zdt_multi_t *mb, uint8_t *buf, uint16_t cap);

/**
 * @brief 向 0xAA 多电机帧追加一条已经组好的完整子命令
 * @param mb      拼帧器
 * @param sub     完整子命令，必须自带末尾 0x6B，且地址不能为 0
 * @param sub_len 子命令长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_multi_add_raw(zdt_multi_t *mb,
                               const uint8_t *sub,
                               uint16_t sub_len);

/**
 * @brief 向 0xAA 多电机帧追加一条 FW_Emm F6 速度子命令
 * @param mb   拼帧器
 * @param addr 电机地址，1~255
 * @param spd  速度参数，1 LSB=0.1 RPM
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 *
 * @note
 *  X42S 的 0xAA 是“把多个命令合成一个物理帧发送”的独立功能。
 *  本接口在子命令中使用 sync=0；整组四轮命令不再额外发送 00 FF 66 6B。
 *  如果需要传统缓存触发流程，请使用 zdt_cmd_speed_buffered()
 *  配合 zdt_cmd_sync_all()。
 */
zdt_status_t zdt_multi_add_speed(zdt_multi_t *mb,
                                 uint8_t addr,
                                 const zdt_speed_t *spd);

/**
 * @brief 完成 0xAA 多电机整帧：追加外层 0x6B 并回填总字节数
 * @param mb  拼帧器
 * @param len 输出最终整帧长度
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_RES
 */
zdt_status_t zdt_multi_done(zdt_multi_t *mb, uint16_t *len);

/**
 * @brief 解析一帧电机返回（位置 / ACK / 完成 / 错误）
 * @param data 返回帧缓冲
 * @param len  可用字节数
 * @param out  解析结果
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR
 */
zdt_status_t zdt_decode(const uint8_t *data, uint16_t len, zdt_rx_t *out);

/** @brief 构建立即停止命令 addr FE 98 00 6B（CAN/UART 共用逻辑帧）。 */
zdt_status_t zdt_cmd_stop(uint8_t *buf, uint16_t cap, uint8_t addr,
                           uint16_t *len);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_CMD_H */
