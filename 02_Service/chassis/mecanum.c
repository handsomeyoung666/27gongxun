/**
 * @file
 * @brief 麦轮正逆解 位姿积分和直线转弯速度规划
 */
#include "mecanum.h"

#include <math.h>
#include "board_chassis_config.h"

#define MECANUM_PI            3.14159265358979323846f
#define MECANUM_RAD_PER_DEG   (MECANUM_PI / 180.0f)
#define MECANUM_RADIUS_MM     ((CHASSIS_WHEELBASE_MM + CHASSIS_TRACK_MM) * 0.5f) /* 半轴距与半轮距之和 */

float mecanum_wrap_deg(float degrees)
{
    float angle = fmodf(degrees, 360.0f);
    if (angle >= 180.0f) {
        angle -= 360.0f;
    } else if (angle < -180.0f) {
        angle += 360.0f;
    }
    return angle;
}

/**
 * @brief 将四轮轮缘位移分解为车体平移和航向增量
 * @param wheel_mm 按左后 左前 右前 右后排列的轮缘位移 单位毫米
 * @return 向前和向左的位移增量以及逆时针为正的航向增量
 */
mecanum_delta_t mecanum_forward(const float wheel_mm[MECANUM_WHEEL_COUNT])
{
    const float lb = wheel_mm[0] * 0.25f;
    const float lf = wheel_mm[1] * 0.25f;
    const float rf = wheel_mm[2] * 0.25f;
    const float rb = wheel_mm[3] * 0.25f;
    return (mecanum_delta_t){
        lb + lf + rf + rb,
        lb - lf + rf - rb,
        (-lb - lf + rf + rb) / (MECANUM_RADIUS_MM * MECANUM_RAD_PER_DEG)
    };
}

/**
 * @brief 用周期中间航向将车体位移转到世界系
 * @param pose 待更新的世界系位姿
 * @param body 当前积分窗口的车体系位移和航向增量
 */
void mecanum_integrate(chassis_pose_t *pose, mecanum_delta_t body)
{
    const float mid = (pose->yaw_deg + 0.5f * body.dyaw_deg) * MECANUM_RAD_PER_DEG;
    const float c = cosf(mid);
    const float s = sinf(mid);
    pose->x_mm += c * body.dx_mm - s * body.dy_mm;
    pose->y_mm += s * body.dx_mm + c * body.dy_mm;
    pose->yaw_deg = mecanum_wrap_deg(pose->yaw_deg + body.dyaw_deg);
}

/**
 * @brief 将车体系速度分配给四轮并按最快轮同比例限幅
 * @param body 车体系平移速度和角速度
 * @param speed_x10 按固定轮序输出轮速 单位十分之一转每分钟
 */
void mecanum_inverse(chassis_velocity_t body, int16_t speed_x10[MECANUM_WHEEL_COUNT])
{
    const float rotate = body.wz_deg_s * MECANUM_RAD_PER_DEG * MECANUM_RADIUS_MM;
    const float k = 600.0f / (MECANUM_PI * CHASSIS_WHEEL_DIAMETER_MM);
    const float speed[MECANUM_WHEEL_COUNT] = {
        (body.vx_mm_s + body.vy_mm_s - rotate) * k,
        (body.vx_mm_s - body.vy_mm_s - rotate) * k,
        (body.vx_mm_s + body.vy_mm_s + rotate) * k,
        (body.vx_mm_s - body.vy_mm_s + rotate) * k
    };
    float peak = CHASSIS_MAX_WHEEL_RPM * 10.0f;
    for (unsigned i = 0; i < MECANUM_WHEEL_COUNT; ++i) {
        peak = fmaxf(peak, fabsf(speed[i]));
    }
    const float scale = CHASSIS_MAX_WHEEL_RPM * 10.0f / peak;
    for (unsigned i = 0; i < MECANUM_WHEEL_COUNT; ++i) {
        speed_x10[i] = (int16_t)lroundf(speed[i] * scale);
    }
}

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(limit, value));
}

static float approach(float previous, float target, float max_step)
{
    return previous + clamp(target - previous, max_step);
}

chassis_velocity_t mecanum_ramp(const chassis_tuning_t *tuning, chassis_velocity_t previous,
                                 chassis_velocity_t target, float dt_s)
{
    const float target_speed = hypotf(target.vx_mm_s, target.vy_mm_s);
    const float previous_speed = hypotf(previous.vx_mm_s, previous.vy_mm_s);
    const float dx = target.vx_mm_s - previous.vx_mm_s;
    const float dy = target.vy_mm_s - previous.vy_mm_s;
    const float distance = hypotf(dx, dy);
    /* 对平移速度差向量整体限步 等比例逼近目标速度 */
    const float rate = target_speed > previous_speed ? tuning->linear_accel : tuning->linear_decel;
    const float fraction = distance > 0.0f ? fminf(1.0f, rate * dt_s / distance) : 1.0f;
    const float angular_rate = fabsf(target.wz_deg_s) > fabsf(previous.wz_deg_s)
        ? tuning->turn_accel : tuning->turn_decel;
    return (chassis_velocity_t){
        previous.vx_mm_s + dx * fraction,
        previous.vy_mm_s + dy * fraction,
        approach(previous.wz_deg_s, target.wz_deg_s, angular_rate * dt_s)
    };
}

void mecanum_start_line(mecanum_motion_t *motion, chassis_pose_t pose,
                         float x_mm, float y_mm, float travel_yaw_deg, mecanum_turn_goal_t after)
{
    const float dx = x_mm - pose.x_mm;
    const float dy = y_mm - pose.y_mm;
    const float length = hypotf(dx, dy);
    *motion = (mecanum_motion_t){
        .phase = CHASSIS_MOTION_LINE,
        .target = {x_mm, y_mm, mecanum_wrap_deg(travel_yaw_deg)},
        .direction_x = length > 0.0f ? dx / length : 1.0f,
        .direction_y = length > 0.0f ? dy / length : 0.0f,
        .next_turn = after
    };
}

/**
 * @brief 初始化原地转弯并清除上阶段的速度和停稳计数
 * @param motion 待初始化的动作状态
 * @param pose 转弯起始位姿
 * @param yaw_deg 世界系目标航向 单位度
 */
static void start_turn_to_heading(mecanum_motion_t *motion, chassis_pose_t pose, float yaw_deg)
{
    *motion = (mecanum_motion_t){
        .phase = CHASSIS_MOTION_TURN,
        .target = {pose.x_mm, pose.y_mm, mecanum_wrap_deg(yaw_deg)}
    };
}

void mecanum_start_turn(mecanum_motion_t *motion, chassis_pose_t pose, chassis_turn_t dir)
{
    start_turn_to_heading(motion, pose, pose.yaw_deg + (float)dir * 90.0f);
}

/**
 * @brief 累计连续满足到位和停稳条件的新样本
 * @param motion 当前动作状态
 * @param condition 本拍是否满足全部停稳条件
 * @param new_feedback 本拍是否更新了里程计
 * @param required_samples 判定停稳所需的样本数
 * @return 是否达到停稳所需的样本数
 */
static bool settled(mecanum_motion_t *motion, bool condition, bool new_feedback,
                     unsigned required_samples)
{
    if (!condition) {
        motion->settled_samples = 0U;
    } else if (new_feedback) {
        ++motion->settled_samples;
    }
    return motion->settled_samples >= required_samples;
}

/**
 * @brief 用剩余距离规划沿线速度并补偿横向和航向误差
 * @param tuning 动作启动时采用的参数
 * @param motion 保存直线方向和目标位姿的动作状态
 * @param pose 当前世界系位姿
 * @param remaining_mm 距离位置容差边界的剩余距离 单位毫米
 * @param yaw_error 目标平移航向与当前航向的最短角差 单位度
 * @return 世界系平移速度和目标角速度
 */
static chassis_velocity_t line_target(const chassis_tuning_t *tuning, const mecanum_motion_t *motion,
                                       chassis_pose_t pose, float remaining_mm, float yaw_error)
{
    chassis_velocity_t target = {
        .wz_deg_s = clamp(yaw_error * tuning->yaw_kp,
                          fminf(tuning->turn_max, CHASSIS_HOLD_YAW_MAX_DEG_S))
    };
    if (remaining_mm <= 0.0f) {
        return target;
    }

    const float dx = motion->target.x_mm - pose.x_mm;
    const float dy = motion->target.y_mm - pose.y_mm;
    const float along = dx * motion->direction_x + dy * motion->direction_y;
    const float cross = -dx * motion->direction_y + dy * motion->direction_x;
    /* 按剩余沿线距离计算制动上限 越过目标后沿原直线反向纠偏 */
    const float braking_speed = sqrtf(2.0f * tuning->linear_decel * fabsf(along));
    const float forward = copysignf(fminf(tuning->linear_max, braking_speed), along);
    const float side = clamp(cross * tuning->cross_kp, CHASSIS_CROSS_MAX_MM_S);
    target.vx_mm_s = forward * motion->direction_x - side * motion->direction_y;
    target.vy_mm_s = forward * motion->direction_y + side * motion->direction_x;
    const float speed = hypotf(target.vx_mm_s, target.vy_mm_s);
    /* 按到位容差边界限制合速度 同时约束越过目标后的反向纠偏 */
    const float stop_speed = sqrtf(2.0f * tuning->linear_decel * remaining_mm);
    const float speed_limit = fminf(tuning->linear_max, stop_speed);
    if (speed > speed_limit) {
        const float scale = speed_limit / speed;
        target.vx_mm_s *= scale;
        target.vy_mm_s *= scale;
    }
    return target;
}

bool mecanum_motion_step(const chassis_tuning_t *tuning, mecanum_motion_t *motion, chassis_pose_t pose,
                         chassis_velocity_t measured, bool new_feedback, float dt_s,
                         chassis_velocity_t *command)
{
    const bool translation_stopped =
        hypotf(measured.vx_mm_s, measured.vy_mm_s) <= tuning->stop_linear;
    const bool rotation_stopped = fabsf(measured.wz_deg_s) <= tuning->stop_angular;
    if (motion->phase == CHASSIS_MOTION_LINE) {
        const float remaining_mm = hypotf(motion->target.x_mm - pose.x_mm,
                                          motion->target.y_mm - pose.y_mm) - tuning->position_tol;
        const bool at_position = remaining_mm <= 0.0f;
        const float yaw_error = mecanum_wrap_deg(motion->target.yaw_deg - pose.yaw_deg);
        const bool line_stopped = at_position && translation_stopped && rotation_stopped &&
                                  fabsf(yaw_error) <= tuning->yaw_tol;
        const mecanum_turn_goal_t next_turn = motion->next_turn;
        const bool turns_next = next_turn.absolute || next_turn.angle_deg != 0.0f;
        /* 组合动作收到一组满足条件的新反馈就切换 独立直线动作等待多组确认 */
        if (!settled(motion, line_stopped, new_feedback,
                     turns_next ? 1U : (unsigned)tuning->settle)) {
            motion->world_command = mecanum_ramp(tuning, motion->world_command,
                line_target(tuning, motion, pose, remaining_mm, yaw_error), dt_s);
            const float yaw = pose.yaw_deg * MECANUM_RAD_PER_DEG;
            const float c = cosf(yaw);
            const float s = sinf(yaw);
            const chassis_velocity_t world = motion->world_command;
            /* 将世界系平移速度旋转到车体系 角速度沿用原方向 */
            *command = (chassis_velocity_t){c * world.vx_mm_s + s * world.vy_mm_s,
                                          -s * world.vx_mm_s + c * world.vy_mm_s, world.wz_deg_s};
            return false;
        }
        if (!turns_next) {
            *command = (chassis_velocity_t){0};
            return true;
        }
        const float target_yaw = next_turn.absolute ? next_turn.angle_deg : pose.yaw_deg + next_turn.angle_deg;
        start_turn_to_heading(motion, pose, target_yaw);
    }

    /* 使用最短角差确定转向 在到位容差内累计停稳样本 */
    const float yaw_error = mecanum_wrap_deg(motion->target.yaw_deg - pose.yaw_deg);
    const float error_magnitude = fabsf(yaw_error);
    const float remaining_angle = error_magnitude - tuning->turn_yaw_tol;
    const bool at_heading = remaining_angle <= 0.0f;
    if (settled(motion, at_heading && translation_stopped && rotation_stopped,
                new_feedback, (unsigned)tuning->settle)) {
        *command = (chassis_velocity_t){0};
        return true;
    }
    /* 同时满足对准区入口限速和容差边界停车限速 */
    const float to_approach = fmaxf(error_magnitude - tuning->turn_brake_margin, 0.0f);
    const float approach_speed = CHASSIS_TURN_APPROACH_DEG_S;
    const float entry_speed = sqrtf(approach_speed * approach_speed + 2.0f * tuning->turn_decel * to_approach);
    const float braking_speed = sqrtf(2.0f * tuning->turn_decel * fmaxf(remaining_angle, 0.0f));
    const chassis_velocity_t target = {
        .wz_deg_s = copysignf(fminf(tuning->turn_max, fminf(entry_speed, braking_speed)), yaw_error)
    };
    motion->world_command = mecanum_ramp(tuning, motion->world_command, target, dt_s);
    *command = motion->world_command;
    return false;
}
