/**
 * @file
 * @brief 智能搬运赛场的固化路网 地图校验和里程计坐标转换
 * @note 本文件由地图生成脚本根据共享场景数据生成
 */
#include "field_map.h"
#include <stddef.h>
#include <math.h>

/** @brief 两个启停区中心和初始车头在固定地图中的航向 */
/* 两区各自以停车位为原点 坐标轴沿用 2 区的出发方向 */
static const nav_start_frame_t frames[2] = {
    {{2250, 2250}, -90},
    {{2250, 150}, 90}
};

/** @brief 固定地图坐标系下的赛场路网 所有坐标和尺寸均以毫米表示 */
static const nav_map_t map = {
    /* 固定地图场界按最小横纵坐标和对应轴长记录 */
    .bounds={0, 0, 2400, 2400},
    /* 节点下标供路段端点和任务阶段引用 */
    .nodes={
        {2105, 2120}, /* 一号启停区接入点 */
        {2105, 1200}, /* 二维码识别接近点 */
        {2105, 340},  /* 二号启停区接入点 */  
        {1200, 360},  /* 加工区接近点 */  
        {1200, 2120}, /* 原料区接近点 */
        {1200, 1200}, /* 中央路口 */
        {360, 1200},  /* 暂存区接近点 */  
        {320, 2120},  /* 外围节点7 */  
        {320, 340}    /* 外围节点8 */  
    },
    .road_count=12, .area_count=6,
    /* 路段编号对外返回 折线按起点到终点的顺序排列 */
    .roads={
        {.id=1, .a=0, .b=1, .count=2, .points={{2105, 2120}, {2105, 1200}}},
        {.id=2, .a=1, .b=2, .count=2, .points={{2105, 1200}, {2105, 340}}},
        {.id=3, .a=0, .b=4, .count=2, .points={{2105, 2120}, {1200, 2120}}},
        {.id=4, .a=1, .b=5, .count=2, .points={{2105, 1200}, {1200, 1200}}},
        {.id=5, .a=2, .b=3, .count=2, .points={{2105, 340}, {1200, 360}}},
        {.id=6, .a=4, .b=5, .count=2, .points={{1200, 2120}, {1200, 1200}}},
        {.id=7, .a=5, .b=3, .count=2, .points={{1200, 1200}, {1200, 360}}},
        {.id=8, .a=4, .b=7, .count=2, .points={{1200, 2120}, {320, 2120}}},
        {.id=9, .a=5, .b=6, .count=2, .points={{1200, 1200}, {360, 1200}}},
        {.id=10, .a=3, .b=8, .count=2, .points={{1200, 360}, {320, 340}}},
        {.id=11, .a=7, .b=6, .count=2, .points={{320, 2120}, {360, 1200}}},
        {.id=12, .a=6, .b=8, .count=2, .points={{360, 1200}, {320, 340}}}
    },
    /* 静态禁行矩形依次记录起点横坐标 纵坐标 横向尺寸和纵向尺寸 */
    .areas={
        {550, 550, 450, 450},
        {1400, 550, 450, 450},
        {550, 1400, 450, 450},
        {1400, 1400, 450, 450},
        {0, 910, 150, 580},
        {910, 0, 580, 150}
    }
};

/** @brief 返回供规划器查询的只读地图 */
const nav_map_t *field_map_get(void) { 
    return &map; 
}

/** @brief 返回包含场界 出发区坐标定义和工位航向的地图 CRC32 */
uint32_t field_map_checksum(void) { 
    return 0x7D77A904U;
}

/** @brief 将一号或二号启停区映射到对应的接入节点 */
bool field_map_get_start_node(uint8_t zone, int *node) {
    if (node == NULL || (zone != 1U && zone != 2U)) {
        return false;
    }
    *node = zone == 1U ? FIELD_NODE_START_1 : FIELD_NODE_START_2;
    return true;
}


/** @brief 按一号或二号启停区读取坐标系原点和朝向 */
bool field_map_get_frame(uint8_t zone, nav_start_frame_t *out) {
    if (out==NULL || zone<1U || zone>2U) {
        return false;
    }
    *out=frames[zone-1U];
    return true;
}

/** @brief 先减去地图中的出发原点 再旋转到里程计坐标轴 */
bool field_map_to_odom(uint8_t zone, nav_point_t point, nav_point_t *out) {
    nav_start_frame_t frame;
    if (out==NULL || !isfinite(point.x) || !isfinite(point.y) || !field_map_get_frame(zone,&frame)) {
        return false;
    }
    *out=(nav_point_t){point.y-frame.origin.y,frame.origin.x-point.x};
    return isfinite(out->x) && isfinite(out->y);
}

/** @brief 将里程计坐标旋回地图轴 再加上地图中的出发原点 */
bool field_map_to_fixed(uint8_t zone, nav_point_t point, nav_point_t *out) {
    nav_start_frame_t frame;
    if (out==NULL || !isfinite(point.x) || !isfinite(point.y) || !field_map_get_frame(zone,&frame)) {
        return false;
    }
    *out=(nav_point_t){frame.origin.x-point.y,frame.origin.y+point.x};
    return isfinite(out->x) && isfinite(out->y);
}

/**
 * @brief 将固定地图中的轴对齐矩形转换为里程计矩形
 * @param zone 启停区编号 一或二
 * @param area 固定地图中的矩形 单位毫米
 * @param out 输出最小横纵坐标和沿轴的尺寸
 * @return 成功转换矩形时返回真
 * @note 里程计坐标轴相对地图轴逆时针旋转九十度 用两个对角点即可确定矩形
 */
static bool transform_area(uint8_t zone, nav_area_t area, nav_area_t *out) {
    nav_point_t a,b;
    if (!field_map_to_odom(zone,(nav_point_t){area.x,area.y},&a) ||
        !field_map_to_odom(zone,(nav_point_t){area.x+area.w,area.y+area.h},&b)) return false;
    *out=(nav_area_t){fmin(a.x,b.x),fmin(a.y,b.y),fabs(b.x-a.x),fabs(b.y-a.y)};
    return true;
}

/** @brief 在障碍校验和地图构建时取得里程计坐标系下的场界 */
bool field_map_odom_bounds(uint8_t zone, nav_area_t *out) {
    return out!=NULL && transform_area(zone,map.bounds,out);
}

/** @brief 复制静态路网并将全部几何数据转换为里程计坐标 */
bool field_map_build_odom(uint8_t zone, nav_map_t *out) {
    nav_area_t bounds;
    if (out==NULL || !field_map_odom_bounds(zone,&bounds)) return false;
    *out=map;out->bounds=bounds;
    for (int i=0;i<NAV_NODES;i++) (void)field_map_to_odom(zone,map.nodes[i],&out->nodes[i]);
    for (int i=0;i<map.road_count;i++)
        for (int j=0;j<map.roads[i].count;j++)
            (void)field_map_to_odom(zone,map.roads[i].points[j],&out->roads[i].points[j]);
    for (int i=0;i<map.area_count;i++) (void)transform_area(zone,map.areas[i],&out->areas[i]);
    return true;
}

double field_map_start_heading(uint8_t zone) {
    nav_start_frame_t frame;
    return field_map_get_frame(zone,&frame)?nav_wrap_heading(frame.map_yaw-frames[1].map_yaw):0.0;
}

/** @brief 工位共用目标航向 回库使用对应停车位的起始航向 */
double field_map_target_heading(int node, double incoming_yaw) {
    switch(node) {
    case 3: return -90;
    case 4: return 90;
    case 6: return -180;
    case FIELD_NODE_START_1: return field_map_start_heading(1U);
    case FIELD_NODE_START_2: return field_map_start_heading(2U);
    case FIELD_NODE_QR: return 0.0;
    default: return incoming_yaw;
    }
}
