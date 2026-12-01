/**
 * @file
 * @brief 麦轮运动学和底盘动作计算
 */
#ifndef MECANUM_H
#define MECANUM_H

#include "chassis_service.h"

#define MECANUM_WHEEL_COUNT CHASSIS_WHEEL_COUNT /* 轮序固定为左后 左前 右前 右后 */

/** @brief 单次积分所用的车体系平移和航向增量 */
typedef struct {
    float dx_mm;    /* 向前的位移增量 单位毫米 */
    float dy_mm;    /* 向左的位移增量 单位毫米 */
    float dyaw_deg; /* 逆时针为正的航向增量 单位度 */
} mecanum_delta_t;

/** @brief 直线结束后的转弯目标 相对零度表示到点停车 */
typedef struct {
    float angle_deg; /* 相对转角或世界系目标航向 */
    bool absolute;   /* 使用世界系目标航向 */
    unsigned settle_samples; /* 转弯到位所需的停稳反馈组数 */
} mecanum_turn_goal_t;

/** @brief 直线和原地转弯共用的动作状态 */
typedef struct {
    chassis_motion_phase_t phase;      /* 当前动作阶段 */
    chassis_pose_t target;             /* 目标位置和目标航向 */
    float direction_x;                 /* 直线单位方向的世界系横分量 */
    float direction_y;                 /* 直线单位方向的世界系纵分量 */
    mecanum_turn_goal_t next_turn;      /* 直线结束后的转弯目标 */
    chassis_velocity_t world_command;  /* 上一拍的世界系平移速度和角速度 转弯时只有角速度 */
    unsigned settled_samples;          /* 连续满足停稳条件的新反馈数 */
    unsigned required_settle_samples;  /* 当前阶段要求的停稳反馈组数 */
    bool line_braking;                  /* 直线进入到位范围后正在停车 */
} mecanum_motion_t;

/**
 * @brief 将航向归一化到负一百八十度至正一百八十度
 * @param degrees 航向或航向误差
 * @return 归一化结果 含负一百八十度且不含正一百八十度
 */
float mecanum_wrap_deg(float degrees);

/**
 * @brief 根据四轮位移求麦轮底盘正解
 * @param wheel_mm 左后 左前 右前 右后轮的轮缘位移 单位毫米
 * @return 车体系平移增量和逆时针为正的航向增量
 */
mecanum_delta_t mecanum_forward(const float wheel_mm[MECANUM_WHEEL_COUNT]);

/**
 * @brief 用中间航向将车体系增量积分到世界系
 * @param pose 待原地更新的世界系位姿
 * @param body 本周期的车体系增量
 */
void mecanum_integrate(chassis_pose_t *pose, mecanum_delta_t body);

/**
 * @brief 求麦轮逆解并等比限制整组轮速
 * @param body 车体系目标速度
 * @param speed_x10 按固定轮序输出轮速 单位十分之一转每分钟
 */
void mecanum_inverse(chassis_velocity_t body, int16_t speed_x10[MECANUM_WHEEL_COUNT]);

/**
 * @brief 按实际周期和加减速上限逼近目标速度
 * @param tuning 动作启动时采用的参数
 * @param previous 上一拍输出速度
 * @param target 本拍目标速度 与上一拍使用同一坐标系
 * @param dt_s 本拍限速所用间隔 单位秒
 * @return 限制变化量后的本拍速度
 */
chassis_velocity_t mecanum_ramp(const chassis_tuning_t *tuning, chassis_velocity_t previous,
                                 chassis_velocity_t target, float dt_s);

/**
 * @brief 记录直线方向和目标平移航向并清零动作状态
 * @param motion 待初始化的动作状态
 * @param pose 起步世界系位姿
 * @param x_mm 目标世界系 X 坐标 单位毫米
 * @param y_mm 目标世界系 Y 坐标 单位毫米
 * @param travel_yaw_deg 平移过程要保持的世界系航向 单位度
 * @param after 到点后的转弯目标 相对零度表示只执行直线
 * @param settle_samples 直线结束所需的连续停稳反馈组数
 */
void mecanum_start_line(mecanum_motion_t *motion, chassis_pose_t pose,
                         float x_mm, float y_mm, float travel_yaw_deg, mecanum_turn_goal_t after,
                         unsigned settle_samples);

/**
 * @brief 记录相对当前航向九十度的原地转弯目标
 * @param motion 待初始化的动作状态
 * @param pose 转弯起始世界系位姿
 * @param dir 左转或右转
 * @param settle_samples 转弯结束所需的连续停稳反馈组数
 */
void mecanum_start_turn(mecanum_motion_t *motion, chassis_pose_t pose, chassis_turn_t dir,
                        unsigned settle_samples);

/**
 * @brief 计算当前动作的一拍速度并处理阶段切换
 * @param tuning 动作启动时采用的参数
 * @param motion 正在执行的直线或转弯状态
 * @param pose 最新的世界系位姿
 * @param measured 最新的车体系实测速度
 * @param new_feedback 本轮是否取得新的里程计结果
 * @param dt_s 本拍限速所用间隔 单位秒
 * @param command 输出车体系速度 完成时输出零速度
 * @note 直线接转弯时一组满足停稳条件的新反馈即可切换 最终到位仍需连续新反馈确认
 * @return 整个动作是否完成
 */
bool mecanum_motion_step(const chassis_tuning_t *tuning, mecanum_motion_t *motion, chassis_pose_t pose,
                         chassis_velocity_t measured, bool new_feedback, float dt_s,
                         chassis_velocity_t *command);

#endif
