/**
 * @file
 * @brief 底盘服务的命令和状态接口
 */
#ifndef CHASSIS_SERVICE_H
#define CHASSIS_SERVICE_H

#include <stdbool.h>
#include <stdint.h>
#include "platform_error.h"
#include "can_port.h"

/** @brief 世界系位姿 位置单位为毫米 航向单位为度 逆时针为正 */
typedef struct {
    float x_mm;     /* 沿世界系 X 轴的坐标 */
    float y_mm;     /* 沿世界系 Y 轴的坐标 */
    float yaw_deg;  /* 车头相对世界系 X 轴的航向 */
} chassis_pose_t;

/** @brief 车体系速度 线速度单位为毫米每秒 角速度单位为度每秒 */
typedef struct {
    float vx_mm_s;  /* 向前为正 */
    float vy_mm_s;  /* 向左为正 */
    float wz_deg_s; /* 逆时针为正 */
} chassis_velocity_t;

/** @brief 运行时可调整的速度规划和停稳参数 使用板级配置作为上电默认值 */
typedef struct {
#define CHASSIS_TUNING_FIELD(name, initial, min, max) float name;
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
} chassis_tuning_t;

/** @brief 原地九十度转弯方向 左转对应正航向 */
typedef enum {
    CHASSIS_RIGHT = -1,
    CHASSIS_LEFT = 1
} chassis_turn_t;

/** @brief 电机使能和故障状态 */
typedef enum {
    CHASSIS_BOOT,
    CHASSIS_DISARMED,
    CHASSIS_ARMING,
    CHASSIS_READY,
    CHASSIS_FAULT
} chassis_mode_t;

/** @brief 当前动作阶段 直线接转弯时依次经过直线和原地转弯 */
typedef enum {
    CHASSIS_MOTION_IDLE,
    CHASSIS_MOTION_VELOCITY,
    CHASSIS_MOTION_LINE,
    CHASSIS_MOTION_TURN
} chassis_motion_phase_t;

/** @brief 动作结果可区分到位 取消和故障 */
typedef enum {
    CHASSIS_ACTION_IDLE,
    CHASSIS_ACTION_RUNNING,
    CHASSIS_ACTION_DONE,
    CHASSIS_ACTION_CANCELLED,
    CHASSIS_ACTION_FAULT
} chassis_action_result_t;

#define CHASSIS_WHEEL_COUNT 4U /* 固定轮序为左后 左前 右前 右后 */
#define CHASSIS_ARM_NO_FAILED_SLOT 0xFFU /* 没有可定位的故障轮位 */

/** @brief 首次故障触发的处理阶段 组命令故障没有可定位的单轮 */
typedef enum {
    CHASSIS_FAULT_NONE, CHASSIS_FAULT_INIT, CHASSIS_FAULT_SHUTDOWN,
    CHASSIS_FAULT_CAN_POLL, CHASSIS_FAULT_WHEEL_READ, CHASSIS_FAULT_ODOM_JUMP, /* 保留旧编号5 当前不再触发 */
    CHASSIS_FAULT_POSITION_TIMEOUT, CHASSIS_FAULT_MOTOR_REPORT,
    CHASSIS_FAULT_ARM_ODOM, CHASSIS_FAULT_ARM_TIMEOUT, CHASSIS_FAULT_ARM_REPORT,
    CHASSIS_FAULT_ARM_COMMAND, CHASSIS_FAULT_REQUEST_STATE,
    CHASSIS_FAULT_MOTION_ODOM, CHASSIS_FAULT_MOTION_TX,
    CHASSIS_FAULT_QUERY_TX, CHASSIS_FAULT_STOP_TX
} chassis_fault_source_t;

/** @brief 首次故障发生时的单轮反馈及其积分基准 */
typedef struct {
    int64_t previous_raw, current_raw;                  /* 积分基准计数和最近的原始轮位计数 */
    uint32_t position_age_ms, flags_age_ms, position_sequence; /* 位置回包年龄 状态回包年龄 位置回包序号 */
    uint32_t previous_ms, current_ms;                   /* 基准位置和当前轮位的回包接收时间 */
    uint8_t address, flags, faults;                     /* ZDT 地址 最近状态标志 当前故障位 */
    bool position_valid, flags_valid;                   /* 位置回包和状态回包是否各自有效 */
} chassis_fault_wheel_t;

/**
 * @brief 在故障停车前冻结的四轮和 CAN 证据
 * @note 同次故障的停车重试保留首次快照 四轮重新使能后允许记录下一次故障
 */
typedef struct {
    /* 事件序号 事件时间 后两项保留旧协议布局 当前均为零 */
    uint32_t sequence, time_ms, sample_dt_ms, allowed_delta_counts;
    chassis_fault_source_t source;                  /* 故障来源 */
    platform_err_t error;                           /* 触发故障的错误码 */
    chassis_mode_t mode;                            /* 故障切换前的使能状态 */
    chassis_motion_phase_t phase;                   /* 故障切换前的动作阶段 */
    uint8_t slot;                                   /* 触发故障的轮位 未知时使用无轮位标记 */
    bool baseline_valid, can_valid;                 /* 积分基准是否存在 CAN 诊断是否读取成功 */
    chassis_fault_wheel_t wheels[CHASSIS_WHEEL_COUNT]; /* 按固定轮序冻结的反馈 */
    core_can_diag_t can;                            /* 触发故障时的 CAN 诊断 */
} chassis_fault_snapshot_t;

/** @brief 单轮诊断保留的历史事件位 */
enum {
    CHASSIS_WHEEL_EVENT_POSITION_TIMEOUT = 1U << 0,
    CHASSIS_WHEEL_EVENT_FLAGS_TIMEOUT    = 1U << 1,
    CHASSIS_WHEEL_EVENT_QUERY_TX         = 1U << 3
};

/** @brief 单轮反馈和当前上电期间记录的异常 */
typedef struct {
    uint32_t position_age_ms; /* UINT32_MAX 表示未收到回包 */
    uint32_t flags_age_ms;    /* UINT32_MAX 表示未收到回包 */
    uint8_t address;          /* ZDT 地址 零表示未知 */
    uint8_t flags;            /* 最近一次查询的状态标志 */
    uint8_t faults;           /* 当前协议和设备故障 */
    uint8_t latched_flags;    /* 曾出现的堵转和保护标志 */
    uint8_t latched_faults;   /* 曾出现的协议和设备故障 */
    uint8_t events;           /* 曾判定的位置超时 使能确认超时或查询发送失败 */
} chassis_wheel_diagnostic_t;

/** @brief 底盘诊断快照 轮序为左后 左前 右前 右后 */
typedef struct {
    uint32_t time_ms;         /* 诊断快照生成时的板端毫秒时刻 */
    chassis_wheel_diagnostic_t wheels[CHASSIS_WHEEL_COUNT];
    float imu_yaw_deg;        /* IMU 原始 Z 轴角度 单位度 */
    uint32_t imu_yaw_age_ms;  /* UINT32_MAX 表示无有效样本 */
    bool imu_yaw_aligned;     /* IMU 航向新鲜且已与里程计对齐 */
} chassis_diagnostics_t;

/** @brief 底盘任务对外发布的状态快照 */
typedef struct {
    chassis_mode_t mode;           /* 电机使能和故障状态 */
    chassis_motion_phase_t phase;  /* 当前正在执行的动作阶段 */
    chassis_action_result_t action; /* 最近一次动作结果 */
    platform_err_t last_error;      /* 最近一次服务错误 */
    chassis_pose_t pose;           /* 世界系位姿 */
    chassis_velocity_t velocity;   /* 车体系实测速度 */
    uint32_t action_sequence;      /* 底盘接管一条运动指令后递增 */
    uint32_t odom_sequence;        /* 每次用新反馈完成积分后递增 */
    bool odom_valid;               /* 基准建立后已完成有效积分且未被作废 */
    bool world_pose_set;           /* 世界系起点已设置且尚有效 */
    bool imu_heading_used;         /* 最近一次积分使用了新的 IMU 航向 */
    bool imu_gyro_used;            /* 最近一次积分使用了 IMU 角速度 */
    bool shutdown_pending;        /* 尚有停车或失能帧待发送 */
    chassis_diagnostics_t diagnostics; /* 本拍的四轮诊断 */
    uint8_t arm_confirmed_mask;    /* 本次使能流程已确认的轮位 */
    uint8_t arm_failed_slot;       /* 本次使能失败的轮位 未知时为 CHASSIS_ARM_NO_FAILED_SLOT */
    chassis_fault_snapshot_t fault; /* 最近一次故障的原始证据 读取快照不触发 CAN */
} chassis_status_t;

/**
 * @brief 初始化服务共享锁
 * @note 仅由底盘任务调用 设备启动和上电停车由首轮底盘周期执行
 * @return 共享锁初始化结果
 */
platform_err_t chassis_init(void);

/**
 * @brief 执行一轮反馈更新和底盘控制
 * @note 仅由底盘任务周期调用
 */
void chassis_step(void);

/**
 * @brief 在控制周期之间及时排空 CAN 接收队列
 * @note 由同一底盘任务调用 仅处理已接收的反馈
 */
void chassis_receive_poll(void);

/**
 * @brief 请求使能四轮
 * @note 逐轮读状态并按需使能 等四轮的新状态确认后进入就绪
 * @return 请求是否接受
 */
platform_err_t chassis_arm(void);

/**
 * @brief 优先提交停车并失能四轮的请求
 * @return 请求是否接受
 */
platform_err_t chassis_disarm(void);

/**
 * @brief 优先提交停车请求并取消当前动作
 * @note 就绪时停车保持电机使能 使能过程中停车同时失能
 * @return 请求是否接受
 */
platform_err_t chassis_stop(void);

/**
 * @brief 提交车体系速度目标 运行中需要周期刷新
 * @param vx 向前速度 毫米每秒
 * @param vy 向左速度 毫米每秒
 * @param wz 逆时针角速度 度每秒
 * @return 命令是否接受
 */
platform_err_t chassis_set_velocity(float vx, float vy, float wz);

/**
 * @brief 设置世界系起点并重建里程计基准
 * @param x_mm 世界系 X 坐标 单位毫米
 * @param y_mm 世界系 Y 坐标 单位毫米
 * @param yaw_deg 世界系航向 逆时针为正
 * @note 以设置之后各轮的新位置反馈建立基准 再从下一组有效反馈开始积分
 * @return 命令是否接受
 */
platform_err_t chassis_set_pose(float x_mm, float y_mm, float yaw_deg);

/**
 * @brief 保持起步航向直线移动到世界坐标点
 * @param x_mm 目标世界系 X 坐标 单位毫米
 * @param y_mm 目标世界系 Y 坐标 单位毫米
 * @note 需要使能和有效的世界系里程计
 * @return 命令是否接受
 */
platform_err_t chassis_move_to(float x_mm, float y_mm);

/**
 * @brief 在当前位置原地转九十度
 * @param dir 左转或右转
 * @note 目标航向以开始动作时的实测航向为基准
 * @return 命令是否接受
 */
platform_err_t chassis_turn_90(chassis_turn_t dir);

/**
 * @brief 直线到点后接原地九十度转弯
 * @param x_mm 目标世界系 X 坐标 单位毫米
 * @param y_mm 目标世界系 Y 坐标 单位毫米
 * @param dir 到点后的转弯方向
 * @note 到点且实测速度满足停稳条件后直接切入原地转弯
 * @return 命令是否接受
 */
platform_err_t chassis_move_then_turn_90(float x_mm, float y_mm, chassis_turn_t dir);

/**
 * @brief 保持起步航向直线到点后转向世界系目标航向
 * @param x_mm 目标世界系 X 坐标 单位毫米
 * @param y_mm 目标世界系 Y 坐标 单位毫米
 * @param yaw_deg 目标世界系航向 逆时针为正
 * @return 命令是否接受
 */
platform_err_t chassis_move_to_heading(float x_mm, float y_mm, float yaw_deg);

/**
 * @brief 按给定航向平移到世界系目标点 停稳后可选原地调向
 * @param x_mm 目标世界系 X 坐标 单位毫米
 * @param y_mm 目标世界系 Y 坐标 单位毫米
 * @param travel_yaw_deg 平移时保持的绝对航向 单位度
 * @param turn_at_end 是否在到点停稳后调向
 * @param end_yaw_deg 调向后的绝对航向 单位度 仅调向时使用
 * @return 请求受理结果
 */
platform_err_t chassis_follow_segment(float x_mm, float y_mm, float travel_yaw_deg,
                                       bool turn_at_end, float end_yaw_deg);

/**
 * @brief 读取底盘状态快照
 * @param out 状态输出
 * @note 返回最近一次发布的状态 无需访问设备
 * @return 快照读取结果
 */
platform_err_t chassis_get_status(chassis_status_t *out);

/**
 * @brief 读取底盘当前采用的运行参数
 * @param out 参数输出
 * @return 参数读取结果
 */
platform_err_t chassis_get_tuning(chassis_tuning_t *out);

/**
 * @brief 空闲时整体更新底盘运行参数
 * @param tuning 经范围检查后生效的参数
 * @note 停稳组数必须为整数 转弯制动余量必须大于转弯到位容差
 * @return 更新结果
 */
platform_err_t chassis_set_tuning(const chassis_tuning_t *tuning);

#endif
