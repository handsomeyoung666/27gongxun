/**
 * @file
 * @brief 导航场景接收 分阶段航向规划和结果查询接口
 */
#ifndef GX_NAVIGATION_SERVICE_H
#define GX_NAVIGATION_SERVICE_H
#include <stdint.h>
#include "platform_error.h"
#include "planner.h"

/** @brief 一次完整搬运任务最多包含的规划阶段数 */
#define NAV_MAX_STAGES 8U
/** @brief 用于能力查询和场景校验的导航协议版本 */
#define NAV_PROTOCOL_VERSION 3U
/** @brief 以所选启停区中心为原点的里程计坐标系编号 */
#define NAV_COORD_ODOM 1U
/** @brief 单页最多返回的路径点数 */
#define NAV_POINT_CHUNK 4U
/** @brief 路径点上限 包含起点及各路段去除共用端点后的点 */
#define NAV_MAX_ROUTE_POINTS (1U + NAV_MAX_ROUTE_EDGES * (NAV_MAX_POINTS - 1U))
/** @brief 动作数上限 包含出库或回库移动 路网移动 到达和至多一次调向 */
#define NAV_MAX_ACTIONS (NAV_MAX_ROUTE_POINTS + 2U)
/** @brief 单页最多返回的动作数 */
#define NAV_ACTION_CHUNK 4U
/** @brief 场景上传允许的连续空闲时间 单位毫秒 */
#define NAV_UPLOAD_TIMEOUT_MS 5000U
/** @brief 从接受规划请求开始的整次规划时限 单位毫秒 */
#define NAV_JOB_TIMEOUT_MS 5000U

/** @brief 导航场景从上传到完成 失败或取消的状态 */
typedef enum { NAV_IDLE, NAV_RECEIVING, NAV_READY, NAV_RUNNING, NAV_DONE, NAV_ERROR, NAV_CANCELLED } nav_service_state_t;
/** @brief 对外发布的导航服务状态错误码 */
typedef enum { NAV_E_NONE, NAV_E_INPUT, NAV_E_MAP, NAV_E_INCOMPLETE, NAV_E_CHECKSUM, NAV_E_NO_PATH,
               NAV_E_TIMEOUT, NAV_E_CANCELLED, NAV_E_NOT_STATIC, NAV_E_SESSION } nav_error_t;

/** @brief 上传场景的头部 障碍数据按索引另行上传 */
typedef struct {
    uint32_t scene_id, map_checksum; /* 场景编号和固化地图的 CRC32 */
    uint8_t zone, coordinate_frame, obstacle_count; /* 启停区 坐标系代号 障碍总数 */
    nav_robot_t robot; /* 用于碰撞检查的车体尺寸 安全余量和里程计坐标系初始航向 */
} nav_scene_header_t;

/** @brief 可跨任务读取的规划状态快照 */
typedef struct {
    uint32_t scene_id;
    nav_service_state_t state;
    nav_error_t error;
    uint8_t total, completed, failed_mask; /* 阶段总数 已计算阶段数和失败阶段位图 */
    bool results_valid; /* 全部阶段计算结束并发布结果后置位 */
} nav_service_status_t;

/** @brief 单个任务阶段的起终点 路线和可选调向事件 */
typedef struct { int from, to; nav_heading_plan_t plan; } nav_stage_result_t;
/** @brief 路径预览中的移动 原地调向和到达动作标记 */
typedef enum { NAV_ACTION_MOVE=1, NAV_ACTION_TURN=2, NAV_ACTION_ARRIVE=3 } nav_action_type_t;
typedef enum {
    NAV_RUN_IDLE, NAV_RUN_ARMING, NAV_RUN_DISPATCH, NAV_RUN_WAIT,
    NAV_RUN_DONE, NAV_RUN_CANCELLED, NAV_RUN_ERROR, NAV_RUN_WAIT_ARM
} nav_run_state_t;

typedef struct {
    uint32_t scene_id;
    nav_run_state_t state;
    platform_err_t error;
    uint8_t stage, total;
    uint16_t action;
} nav_run_status_t;

/** @brief 单条预览动作 位置为里程计坐标 航向单位度 */
typedef struct { nav_action_type_t type; nav_point_t point; double yaw; } nav_action_t;

/* 接口在任务上下文调用 大块工作缓冲由服务静态持有 */

/**
 * @brief 初始化导航服务互斥锁
 * @return 初始化结果或重复初始化错误
 */
platform_err_t nav_service_init(void);

/**
 * @brief 开始接收一个场景并校验地图版本
 * @param header 场景编号 地图校验值 启停区 里程计坐标系编号 障碍数量和车体参数
 * @param now_ms 当前毫秒时间戳
 * @return 场景接收请求的结果
 */
platform_err_t nav_service_begin(const nav_scene_header_t *header, uint32_t now_ms);

/**
 * @brief 保存一条按索引上传的圆形障碍记录
 * @param scene_id 正在接收的场景编号
 * @param index 从零开始的障碍索引
 * @param obstacle 里程计坐标系下的障碍圆心和半径 单位毫米
 * @param now_ms 当前毫秒时间戳
 * @return 障碍记录的接收结果
 */
platform_err_t nav_service_put_obstacle(uint32_t scene_id, uint8_t index, const nav_obstacle_t *obstacle, uint32_t now_ms);

/**
 * @brief 检查障碍索引完整性和校验值并提交可规划的场景
 * @param scene_id 正在接收或已经提交的场景编号
 * @param checksum 头部和障碍数据的场景 CRC32
 * @param now_ms 当前毫秒时间戳
 * @return 场景提交结果
 */
platform_err_t nav_service_commit(uint32_t scene_id, uint32_t checksum, uint32_t now_ms);

/**
 * @brief 请求规划从启停区出发的单段路径或完整搬运任务
 * @param scene_id 已提交的场景编号
 * @param mode 零表示单段模式 一表示完整任务模式
 * @param target 单段模式的目标节点下标 完整任务模式仍须传合法节点下标
 * @param now_ms 当前毫秒时间戳
 * @return 规划请求的受理结果
 */
platform_err_t nav_service_request_plan(uint32_t scene_id, uint8_t mode, uint8_t target, uint32_t now_ms);

/**
 * @brief 读取指定场景的处理进度和错误状态
 * @param scene_id 待查询的场景编号
 * @param out 输出状态快照
 * @return 状态查询结果
 */
platform_err_t nav_service_get_status(uint32_t scene_id, nav_service_status_t *out);

/**
 * @brief 读取已发布结果中被封锁的路段编号
 * @param scene_id 结果所属的场景编号
 * @param stage 从零开始的任务阶段
 * @param phase 零表示按阶段出发航向查询 一表示按阶段目标航向查询
 * @param ids 输出路段编号 数组容量至少为最大路段数
 * @param count 输出封锁路段数量
 * @return 封锁路段查询结果
 */
platform_err_t nav_service_get_blocked(uint32_t scene_id, uint8_t stage, uint8_t phase,
    int ids[NAV_MAX_ROADS], uint8_t *count);

/**
 * @brief 读取一个已发布的规划阶段
 * @param scene_id 结果所属的场景编号
 * @param index 从零开始的阶段索引
 * @param out 输出起终点 路线 调向事件和两种航向的封锁位图
 * @return 阶段查询结果
 */
platform_err_t nav_service_get_stage(uint32_t scene_id, uint8_t index, nav_stage_result_t *out);

/**
 * @brief 分页读取一个规划阶段的里程计路径折线
 * @param scene_id 结果所属的场景编号
 * @param stage 从零开始的任务阶段索引
 * @param offset 从零开始的首个路径点索引
 * @param points 输出本页路径点 按实际行进方向排列 单位毫米
 * @param total 输出包含起点的总点数
 * @param count 输出本页实际写入的点数 每页最多四点
 * @return 点列查询结果 无可行路径时首页成功返回零点
 */
platform_err_t nav_service_get_points(uint32_t scene_id, uint8_t stage, uint16_t offset,
    nav_point_t points[NAV_POINT_CHUNK], uint16_t *total, uint8_t *count);

/**
 * @brief 分页读取一个规划阶段的动作预览
 * @param scene_id 结果所属的场景编号
 * @param stage 从零开始的任务阶段索引
 * @param offset 从零开始的首个动作索引
 * @param actions 输出本页动作及对应里程计坐标和航向
 * @param total 输出整个阶段的动作数
 * @param count 输出本页实际写入的动作数 每页最多四条
 * @return 动作查询结果 无可行路径时首页成功返回零条
 * @note 生成预览供上位机显示
 */
platform_err_t nav_service_get_actions(uint32_t scene_id, uint8_t stage, uint16_t offset,
    nav_action_t actions[NAV_ACTION_CHUNK], uint16_t *total, uint8_t *count);

/**
 * @brief 取消当前场景并作废已提交数据和规划结果
 * @param reason 需要发布的取消原因
 */
void nav_service_cancel(nav_error_t reason);

/** @brief 从已完成的场景启动一次跑图 同场景的重复请求不会再次启动 */
platform_err_t nav_service_start_run(uint32_t scene_id, uint32_t now_ms);
/** @brief 查询跑图进度 */
platform_err_t nav_service_get_run(uint32_t scene_id, nav_run_status_t *out);

/**
 * @brief 查询服务是否在接收场景、计算路径或执行路线
 * @return 处于接收或规划状态时返回真
 */
bool nav_service_is_busy(void);

/**
 * @brief 处理超时并推进地图坐标转换或单段路线规划
 * @param now_ms 当前毫秒时间戳
 * @note 由单个低优先级导航任务周期调用 推进规划和路线执行
 */
void nav_service_process(uint32_t now_ms);

/**
 * @brief 计算协议版本 场景头部和按索引排列的障碍记录的 IEEE CRC32
 * @param header 已完成范围校验的场景头部
 * @param obstacles 已完成范围校验且按索引排列的障碍数组
 * @return 与上位机一致的场景校验值
 * @note 尺寸 坐标和角度乘一千后四舍五入 各字段按小端三十二位输入校验
 */
uint32_t nav_service_scene_checksum(const nav_scene_header_t *header, const nav_obstacle_t *obstacles);
#endif
