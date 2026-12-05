/**
 * @file
 * @brief 机械臂上电参考、到位容差和执行器标定参数
 */
#ifndef BOARD_ARM_CONFIG_H
#define BOARD_ARM_CONFIG_H

/** @brief R 轴设备配置 */
#define ARM_R_ID 0U
#define ARM_R_DIRECTION 1

/** @brief X/Z 反馈编码器每圈计数及驱动每圈控制脉冲数 */
#define ARM_XZ_RAW_PER_REV 65536LL
#define ARM_X_PULSES_PER_REV 3200U /* 1.8 度步距角 16 细分 */
#define ARM_Z_PULSES_PER_REV 3200U /* 1.8 度步距角 16 细分 */

/** @brief X/Z 动作未指定转速或加速度时使用驱动允许的上限 */
#define ARM_XZ_DEFAULT_SPEED_X10 ZDT_RPM_X10_MAX
#define ARM_XZ_DEFAULT_ACCEL ZDT_ACCEL_MAX

/** @brief X/Z 到位反馈容差 单位为编码器计数 */
#define ARM_X_TOL_RAW 64
#define ARM_Z_TOL_RAW 96

/** @brief 夹爪位置和速度均使用舵机原始单位，速度为 0 表示尚未配置 */
#define ARM_GRIP_ID 1U
#define ARM_GRIP_OPEN_POSITION 0U
#define ARM_GRIP_CLOSE_POSITION 0U
#define ARM_GRIP_SPEED 0U
#define ARM_GRIP_TOL_POSITION 10U

/* 标定后填写动作表。ARM_STEP_MOVE 用 target.move.axes 选择本步运动的轴。
 * 例如 ARM_AXIS_X | ARM_AXIS_R 表示 X 和 R 一起运动。选中轴的零目标表示回零。
 */
#ifndef ARM_PICK_STEPS
#define ARM_PICK_STEPS {{.kind = ARM_STEP_NONE}}
#endif
#ifndef ARM_PLACE_STEPS
#define ARM_PLACE_STEPS {{.kind = ARM_STEP_NONE}}
#endif
#ifndef ARM_RETRACT_STEPS
#define ARM_RETRACT_STEPS {{.kind = ARM_STEP_NONE}}
#endif

/* 配置工位与动作编号。默认工位表为空 只执行底盘路线。 */
#ifndef ARM_STATIONS
#define ARM_STATIONS {{.node = -1, .action = ARM_ACTION_NONE}}
#endif

#endif
