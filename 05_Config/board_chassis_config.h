/**
 * @file
 * @brief 四轮底盘几何和控制参数
 */
#ifndef BOARD_CHASSIS_CONFIG_H
#define BOARD_CHASSIS_CONFIG_H

/** @brief 麦轮有效直径 单位毫米 用于轮速和轮位移换算 */
#define CHASSIS_WHEEL_DIAMETER_MM       78.2f

/** @brief 前后轮中心距离 单位毫米 */
#define CHASSIS_WHEELBASE_MM            207.0f

/** @brief 左右轮中心距离 单位毫米 */
#define CHASSIS_TRACK_MM                230.0f

/** @brief 轮子转一圈对应的 0x36 位置计数 初值采用 Emm 固件直连 */
#define CHASSIS_COUNTS_PER_WHEEL_REV    65536.0f

/** @brief 单轮转速上限 单位转每分钟 超限时四轮等比缩放 */
#define CHASSIS_MAX_WHEEL_RPM            250.0f

/** @brief 同步组速命令使用的 ZDT 加速度档位 零表示电机端直接采用目标速度 */
#define CHASSIS_ZDT_ACCEL                  0U

/** @brief 底盘任务的目标运行周期 单位毫秒 */
#define CHASSIS_PERIOD_MS                  20U

/** @brief 里程计累计窗口下限 每轮至少跨一个控制周期才校验并积分 */
#define CHASSIS_ODOM_MIN_WINDOW_MS         CHASSIS_PERIOD_MS

/** @brief 轮位反馈和里程计允许的最大间隔 单位毫秒 */
#define CHASSIS_WHEEL_TIMEOUT_MS          200U

/** @brief 同组四轮位置回包之间允许的最大接收时间差 单位毫秒 */
#define CHASSIS_WHEEL_SKEW_MS              60U

/** @brief 使能确认时允许使用的新状态回包最大年龄 单位毫秒 */
#define CHASSIS_ARM_FLAGS_MAX_AGE_MS      300U

/** @brief 单轮每次使能确认阶段允许等待新状态的时间 单位毫秒 */
#define CHASSIS_ARM_TIMEOUT_MS           1000U

/** @brief 使能中向当前轮再次查询状态的间隔 单位毫秒 */
#define CHASSIS_ARM_FLAGS_PERIOD_MS        50U

/** @brief 手动车体速度指令的刷新超时 单位毫秒 */
#define CHASSIS_COMMAND_TIMEOUT_MS        300U

/** @brief 单个自动动作的总超时 单位毫秒 组合动作从直线起步开始计时 */
#define CHASSIS_ACTION_TIMEOUT_MS       60000U

/** @brief 底盘融合允许使用的 IMU 样本最大年龄 单位毫秒 */
#define CHASSIS_IMU_MAX_AGE_MS             200U

/** @brief IMU 航向安装符号 修正后逆时针转动时航向应增大 */
#define CHASSIS_IMU_YAW_SIGN              1.0f

/** @brief IMU 角速度安装符号 修正后逆时针转动时角速度应为正 */
#define CHASSIS_IMU_GYRO_SIGN             1.0f

/** @brief 车体平移合速度上限 单位毫米每秒 */
#define CHASSIS_LINEAR_MAX_MM_S           800.0f

/** @brief 平移速度指令的加速斜率上限 单位毫米每平方秒 */
#define CHASSIS_LINEAR_ACCEL_MM_S2        500.0f

/** @brief 平移速度指令的减速斜率上限 也用于计算直线制动速度 单位毫米每平方秒 */
#define CHASSIS_LINEAR_DECEL_MM_S2        400.0f

/** @brief 直线末段沿线速度相对位置误差的比例上限 单位每秒 */
#define CHASSIS_LINE_APPROACH_KP            5.0f

/** @brief 直线末段直接朝目标点微调的位置范围 单位毫米 */
#define CHASSIS_LINE_FINE_APPROACH_MM       1.0f

/** @brief 直线横向纠偏的死区上限 单位毫米 */
#define CHASSIS_CROSS_DEADBAND_MM           1.0f

/** @brief 直线跟踪时横向纠偏速度上限 单位毫米每秒 */
#define CHASSIS_CROSS_MAX_MM_S             80.0f

/** @brief 直线横向位置误差到纠偏速度的比例系数 单位每秒 */
#define CHASSIS_CROSS_KP                    2.0f

/** @brief 直线航向误差到纠偏角速度的比例系数 单位每秒 */
#define CHASSIS_HOLD_YAW_KP                3.0f

/** @brief 直线保持起步航向时可用的纠偏角速度上限 单位度每秒 */
#define CHASSIS_HOLD_YAW_MAX_DEG_S        40.0f

/** @brief 原地转弯和手动转向的角速度上限 单位度每秒 */
#define CHASSIS_TURN_MAX_DEG_S           120.0f

/** @brief 角速度指令的加速斜率上限 单位度每平方秒 */
#define CHASSIS_TURN_ACCEL_DEG_S2        360.0f

/** @brief 角速度指令的减速斜率上限 也用于计算转弯制动速度 单位度每平方秒 */
#define CHASSIS_TURN_DECEL_DEG_S2        360.0f

/** @brief 转弯进入低速对准区的剩余角度 单位度 */
#define CHASSIS_TURN_BRAKE_MARGIN_DEG      3.0f

/** @brief 原地转弯和组合转弯的到位角度容差 单位度 */
#define CHASSIS_TURN_YAW_TOL_DEG           0.5f

/** @brief 转弯低速对准阶段的角速度上限 单位度每秒 */
#define CHASSIS_TURN_APPROACH_DEG_S        8.0f

/** @brief 直线到点允许的平面距离误差 单位毫米 */
#define CHASSIS_POSITION_TOL_MM            0.1f

/** @brief 位置容差内为停车过程预留的滞回上限 单位毫米 */
#define CHASSIS_POSITION_HYSTERESIS_MM      1.0f

/** @brief 直线到点允许的航向误差 单位度 */
#define CHASSIS_YAW_TOL_DEG                3.0f

/** @brief 判定平移已停稳时允许的实测合速度上限 单位毫米每秒 */
#define CHASSIS_STOP_LINEAR_MM_S          15.0f

/** @brief 判定转动已停稳时允许的实测角速度幅值上限 单位度每秒 */
#define CHASSIS_STOP_ANGULAR_DEG_S         5.0f

/** @brief 动作完成所需的连续到位和停稳新样本数 */
#define CHASSIS_SETTLE_SAMPLES              3U

#endif
