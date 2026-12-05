/**
 * @file
 * @brief 赛场静态路网 启停区接入节点和坐标转换
 */
#ifndef GX_FIELD_MAP_H
#define GX_FIELD_MAP_H
#include <stdint.h>
#include "planner.h"


/** @brief 比赛任务使用的路网节点编号 与地图节点表下标一致 */
enum { 
    FIELD_NODE_START_1=0,   /* 一号启停区接入点 */
    FIELD_NODE_QR=1,        /* 二维码识别接近点 */
    FIELD_NODE_START_2=2,   /* 二号启停区接入点 */
    FIELD_NODE_PROCESS=3,   /* 加工区接近点 */
    FIELD_NODE_RAW=4,       /* 原料区接近点 */
    FIELD_NODE_CENTER=5,    /* 中央路口 */
    FIELD_NODE_STORAGE=6    /* 暂存区接近点 */
};

/**
 * @brief 读取固化的赛场路网
 * @return 固定地图坐标系下的只读路网指针
 */
const nav_map_t *field_map_get(void);

/**
 * @brief 出发区的里程计坐标系在固定地图中的位姿
 * @note 原点为出发区中心 map_yaw 为起步车头相对固定地图 X 轴的角度
 */
typedef struct { 
    nav_point_t origin; 
    double map_yaw; 
} nav_start_frame_t;

/**
 * @brief 读取所选启停区的里程计原点和初始车头方向
 * @param zone 启停区编号 一或二
 * @param out 输出固定地图中的原点坐标和初始航向
 * @return 成功读取时返回真
 */
bool field_map_get_frame(uint8_t zone, nav_start_frame_t *out);

/** @brief 以 2 区车头为零度时所选停车位的起始航向 */
double field_map_start_heading(uint8_t zone);

/**
 * @brief 将固定地图坐标转换为所选启停区的里程计坐标
 * @param zone 启停区编号 一或二
 * @param map_point 固定地图坐标 单位毫米
 * @param out 输出里程计坐标 单位毫米
 * @return 转换结果有限且参数有效时返回真
 */
bool field_map_to_odom(uint8_t zone, nav_point_t map_point, nav_point_t *out);

/**
 * @brief 将所选启停区的里程计坐标转换为固定地图坐标
 * @param zone 启停区编号 一或二
 * @param odom_point 里程计坐标 单位毫米
 * @param out 输出固定地图坐标 单位毫米
 * @return 转换结果有限且参数有效时返回真
 */
bool field_map_to_fixed(uint8_t zone, nav_point_t odom_point, nav_point_t *out);

/**
 * @brief 求所选启停区里程计坐标系下的矩形场界
 * @param zone 启停区编号 一或二
 * @param out 输出场界矩形 最小横纵坐标允许为负 单位毫米
 * @return 成功转换场界时返回真
 */
bool field_map_odom_bounds(uint8_t zone, nav_area_t *out);

/**
 * @brief 将完整路网转换到所选启停区的里程计坐标系
 * @param zone 启停区编号 一或二
 * @param out 调用方持有的地图工作区 用于保存转换后的节点 路段 禁行区和场界
 * @return 成功构建里程计地图时返回真
 * @note 节点下标和路段编号与固定地图一一对应
 */
bool field_map_build_odom(uint8_t zone, nav_map_t *out);

/**
 * @brief 查询任务节点在里程计坐标系下的目标航向
 * @param node 目标节点下标
 * @param incoming_yaw 进入当前阶段时的航向 单位度
 * @return 工位使用预设航向 启停区使用各自起始航向 其余节点沿用进入航向
 * @note 两个启停区共用同一套里程计目标航向
 */
double field_map_target_heading(int node, double incoming_yaw);

/**
 * @brief 读取固化地图的校验值
 * @return 包含路网 场界 出发区坐标定义和工位航向的地图 CRC32
 */
uint32_t field_map_checksum(void);

/**
 * @brief 查找启停区对应的路网接入节点
 * @param zone 启停区编号 一或二
 * @param node 输出路网节点下标
 * @return 是否成功取得接入节点
 */
bool field_map_get_start_node(uint8_t zone, int *node);
#endif
