/**
 * @file
 * @brief 四轮底盘及机械臂 X 轴和 Z 轴的 ZDT 电机 CAN 适配接口
 * @note  所有接口由同一个任务调用并在该任务内处理 CAN 回包
 */
#ifndef ZDT_MOTOR_ADAPTION_H
#define ZDT_MOTOR_ADAPTION_H

#include <stdbool.h>
#include <stdint.h>
#include "platform_error.h"
#include "zdt_cmd.h"

enum {
    BSP_ZDT_FAULT_PROTOCOL = 1U << 0, /* 回包校验失败或电机报告命令格式错误 */
    BSP_ZDT_FAULT_DEVICE = 1U << 1    /* 电机报告命令执行条件不满足或堵转 */
};

/**
 * @brief 单个电机最近一次有效反馈及其故障状态
 */
typedef struct {
    int64_t position_raw;       /* 0x36 位置原始计数 已统一安装方向 */
    uint32_t position_ms;       /* 最近一次有效位置回包的时间 单位毫秒 */
    uint32_t position_sequence; /* 每收到一帧有效位置回包递增 */
    uint32_t flags_ms;          /* 最近一次有效状态回包的时间 单位毫秒 */
    uint32_t flags_sequence;    /* 每收到一帧有效状态回包递增 */
    uint8_t flags;              /* 0x3A 回包中的电机状态标志 */
    uint8_t faults;             /* 协议和设备故障位 CAN 传输错误由接口返回 */
    uint8_t address;            /* 槽位对应的实际电机地址 */
    uint8_t latched_flags;      /* 上电以来出现过的堵转和保护标志 */
    uint8_t latched_faults;     /* 上电以来出现过的协议和设备故障 */
    bool position_valid;        /* 已收到有效位置回包 */
    bool flags_valid;           /* 已收到有效状态回包 */
    bool flags_refresh_pending; /* 轮位查询被拒绝 需要确认驱动状态 */
} bsp_zdt_state_t;

/**
 * @brief 装配电机对象和槽位并启动 CAN
 * @note 先完成 CubeMX 生成的 CAN1 外设初始化
 * @retval PLATFORM_ERR_OK 电机装配和 CAN 启动成功
 * @return 失败时返回槽位配置或 CAN 端口错误
 */
platform_err_t bsp_zdt_init(void);

/**
 * @brief 轮询 CAN 接收队列并更新反馈缓存
 * @return CAN 端口轮询结果或未初始化错误
 */
platform_err_t bsp_zdt_poll(void);

/** @brief 恢复 CAN 端口 总线恢复后由任务重新请求反馈 */
platform_err_t bsp_zdt_recover(void);

/**
 * @brief 按槽位发送使能命令
 * @param slot 逻辑电机槽位
 * @return 命令发送结果 实际使能状态以新收到的状态回包为准
 */
platform_err_t bsp_zdt_enable(uint32_t slot);

/**
 * @brief 按槽位发送失能命令
 * @param slot 逻辑电机槽位
 * @return 命令发送结果 实际失能状态以新收到的状态回包为准
 */
platform_err_t bsp_zdt_disable(uint32_t slot);

/**
 * @brief 按槽位发送立即停车命令并保持电机使能状态
 * @param slot 逻辑电机槽位
 * @return 命令发送结果
 */
platform_err_t bsp_zdt_stop(uint32_t slot);

/**
 * @brief 使用 0xF6 立即下发单电机目标速度
 * @param slot 逻辑电机槽位
 * @param speed_x10 有符号目标速度 单位十分之一转每分钟 正负对应逻辑方向
 * @param accel 电机加速度档位
 * @return CAN 命令发送结果
 */
platform_err_t bsp_zdt_set_speed_x10(uint32_t slot, int16_t speed_x10, uint8_t accel);

/**
 * @brief 使用 0xFD 下发单电机位置运动
 * @param slot 逻辑电机槽位
 * @param mode 绝对 参考上次目标或参考当前位置的位置模式
 * @param pulse 有符号目标位置量 单位为驱动控制脉冲
 * @param rpm_x10 位置运动速度 单位十分之一转每分钟
 * @param accel 电机加速度档位
 * @return CAN 命令发送结果 实际到位需检查新的位置和状态反馈
 */
platform_err_t bsp_zdt_run_position(uint32_t slot, zdt_pos_mode_t mode,
                                    int32_t pulse, uint16_t rpm_x10, uint8_t accel);

/**
 * @brief 使用 0xAA 多电机命令同步下发四轮目标速度
 * @param speed_x10 按槽位 0 到 3 排列的有符号轮速 每个单位为十分之一转每分钟
 * @param count 轮速数组元素数 当前要求为 4
 * @param accel 四个电机共用的加速度档位
 * @note 使用开启速度细分的 Emm 固件格式
 * @note 四条速度子命令合为一条逻辑帧并按 CAN 包序发送
 * @note 四个电机收到完整组命令后同步执行
 * @return 整组 CAN 分包的发送结果
 */
platform_err_t bsp_zdt_set_group_speed_x10(const int16_t *speed_x10,
                                          uint32_t count, uint8_t accel);

/**
 * @brief 发送实时位置查询
 * @param slot 逻辑电机槽位
 * @note 轮询收到有效回包后更新位置缓存
 * @return 查询命令发送结果
 */
platform_err_t bsp_zdt_request_position(uint32_t slot);

/**
 * @brief 发送电机状态标志查询
 * @param slot 逻辑电机槽位
 * @note 轮询收到有效回包后更新状态缓存
 * @return 查询命令发送结果
 */
platform_err_t bsp_zdt_request_flags(uint32_t slot);

/**
 * @brief 复制指定槽位最近一次有效反馈的快照
 * @param slot 逻辑电机槽位
 * @param out 反馈快照输出 失败时保留调用方原数据
 * @return 快照读取结果
 */
platform_err_t bsp_zdt_get_state(uint32_t slot, bsp_zdt_state_t *out);

#endif
