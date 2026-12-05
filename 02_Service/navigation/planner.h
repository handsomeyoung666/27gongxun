/**
 * @file
 * @brief 赛场路段通行判定 A 星路径搜索和节点原地调向
 * @note 地图 障碍和车体航向使用同一坐标系 坐标及尺寸使用毫米
 * @note 路段按固定航向检查平移扫掠范围 转向余量只用于同距择优
 */
#ifndef GX_OFFLINE_PLANNER_H
#define GX_OFFLINE_PLANNER_H
#include <stdbool.h>
#include <stdint.h>

/** @brief 固化路网节点数 */
#define NAV_NODES 9
/** @brief 单张地图最多包含的路段数 */
#define NAV_MAX_ROADS 32
/** @brief 单条路段折线最多包含的点数 */
#define NAV_MAX_POINTS 8
/** @brief 单张地图最多包含的静态禁行区数 */
#define NAV_MAX_AREAS 16
/** @brief 单个场景最多包含的障碍数 */
#define NAV_MAX_OBSTACLES 64
/** @brief 组合路径最多包含首条路段和一条从调向节点到终点的简单路径 */
#define NAV_MAX_ROUTE_EDGES NAV_NODES
/** @brief 道路通行和同距择优的规划规则版本 */
#define NAV_CLEARANCE_POLICY_VERSION 2U

/** @brief 当前参考坐标系下的二维坐标 单位毫米 */
typedef struct { 
    double x, y; 
} nav_point_t;
/** @brief 轴对齐矩形 记录最小横纵坐标和沿两轴的尺寸 单位毫米 */
typedef struct { 
    double x, y, w, h;
} nav_area_t;
/** @brief 圆形障碍 横纵坐标为圆心 半径单位毫米 */
typedef struct { 
    double x, y, r; 
} nav_obstacle_t;
/** @brief 车体长宽和四周安全余量 航向以当前坐标系的 X 轴为零 逆时针为正 单位度 */
typedef struct { 
    double length, width, margin, yaw; 
} nav_robot_t;
/** @brief 可双向通行的路段 编号独立于数组下标 折线从端点甲排到端点乙 */
typedef struct { 
    int id, a, b, count; 
    nav_point_t points[NAV_MAX_POINTS]; 
} nav_road_t;

/** @brief 赛场场界 节点表 路段表和静态禁行区表 */
typedef struct {
    nav_area_t bounds; /* 矩形场界 起点坐标在里程计坐标系中可以为负 */
    nav_point_t nodes[NAV_NODES];
    int road_count, area_count;
    nav_road_t roads[NAV_MAX_ROADS];
    nav_area_t areas[NAV_MAX_AREAS];
} nav_map_t;

/** @brief 当前场景下的通行结果 按地图节点和路段下标索引 */
typedef struct {
    bool blocked[NAV_MAX_ROADS], node_blocked[NAV_NODES];
    double lengths[NAV_MAX_ROADS]; /* 路段折线总长度 单位毫米 */
    double clearances[NAV_MAX_ROADS]; /* 扫掠轮廓到随机障碍的最小净间距 */
} nav_analysis_t;

/** @brief 路径搜索结果 按行驶顺序记录节点和路段 正路段编号表示从端点甲到端点乙 */
typedef struct {
    bool ok;
    int count, edges[NAV_MAX_ROUTE_EDGES], nodes[NAV_MAX_ROUTE_EDGES+1];
    double length; /* 所有经过路段的总长度 单位毫米 */
} nav_route_t;

/** @brief 一段任务的路线 出发和目标航向以及可选的原地调向事件 */
typedef struct {
    nav_route_t route;
    int turn_index; /* 调向节点下标 零为出库接入点 一为首条路段终点 负一为无需调向 */
    double start_yaw, target_yaw; /* 阶段出发和目标航向 单位度 */
    uint32_t blocked[2]; /* 按路段数组下标记录封锁位 第一组对应出发航向 第二组对应目标航向 */
} nav_heading_plan_t;

/**
 * @brief 将航向归一化到负一百八十度至正一百八十度
 * @param yaw 待归一化的航向 单位度
 * @return 归一化航向 含负一百八十度且不含正一百八十度
 */
double nav_wrap_heading(double yaw);

/**
 * @brief 按出发和目标航向规划一段路线
 * @param map 当前坐标系下的赛场路网
 * @param robot 车体长宽和安全余量
 * @param obstacles 与地图处于同一坐标系的圆形障碍数组
 * @param count 障碍数量
 * @param start 起点节点下标
 * @param goal 终点节点下标
 * @param start_yaw 阶段出发航向 单位度
 * @param target_yaw 阶段目标航向 单位度
 * @param turn_at_start 出库后是否在路网起点调向
 * @param out 输出路线 调向位置和两种航向各自的路段封锁位图
 * @return 输入有效并完成规划分析时返回真 路线是否可行由结果中的路径状态表示
 * @note 常规调向位于首条路段终点 候选节点须与起点相邻且不能是目标节点
 * @note 最短距离优先 同距时选随机障碍净间距较大者 再选旋转余量较大者
 */
bool nav_plan_next_turn(const nav_map_t *map, const nav_robot_t *robot,
    const nav_obstacle_t *obstacles, int count, int start, int goal,
    double start_yaw, double target_yaw, bool turn_at_start, nav_heading_plan_t *out);

/**
 * @brief 校验场景并判定各节点和路段是否可通行
 * @param map 待分析的赛场路网
 * @param robot 车体尺寸 安全余量和本次分析使用的固定航向
 * @param obstacles 与地图处于同一坐标系的圆形障碍数组 数量为零时允许传空指针
 * @param count 障碍数量
 * @param out 输出路段长度和封锁状态
 * @return 输入有效并完成分析时返回真 返回假时分析结果无效
 */
bool nav_analyze(const nav_map_t *map, const nav_robot_t *robot,
                 const nav_obstacle_t *obstacles, int count, nav_analysis_t *out);

/**
 * @brief 在可通行路段中搜索起点到终点的最短路径
 * @param map 本次分析使用的赛场路网
 * @param analysis 同一张地图成功生成的通行分析
 * @param start 起点节点下标
 * @param goal 终点节点下标
 * @param out 输出路径结构 有效输出指针在搜索前会清零
 * @return 找到可通行路径时返回真
 */
bool nav_route(const nav_map_t *map, const nav_analysis_t *analysis,
               int start, int goal, nav_route_t *out);
#endif
