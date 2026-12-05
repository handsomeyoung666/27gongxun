"""Generate immutable C map and CRC from the same scene used by the web page."""
from pathlib import Path
import json, struct, zlib, math
import argparse
parser=argparse.ArgumentParser(description='Generate immutable navigation C map from the shared scene JSON')
parser.add_argument('--scene',type=Path,default=Path(__file__).with_name('navigation_map.json'))
parser.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'02_Service/navigation/field_map.c')
args=parser.parse_args()
scene_path=args.scene
scene=json.loads(scene_path.read_text(encoding='utf-8'))
m=scene['map']
frames=scene['departure_frames']
headings=scene['station_headings']
assert [h['node'] for h in headings]==[3,4,6]
assert [h['yaw'] for h in headings]==[-90,90,-180]
assert [f['zone'] for f in frames]==[1,2], 'Expected departure frames 1 and 2'
assert [f['map_yaw'] for f in frames]==[-90,90], 'This field uses exact quarter-turn departure frames'
for f in frames:
    assert all(isinstance(f[k],(float,int)) and math.isfinite(f[k]) for k in ['x','y','map_yaw'])
    assert 0<=f['x']<=m['size'] and 0<=f['y']<=m['size']
def q(n): return math.floor(n*1000+0.5) if n>=0 else -math.floor(-n*1000+0.5)
words=[3,q(m['size']),len(m['nodes'])]
for n in m['nodes']: words.extend([n['id'],q(n['x']),q(n['y'])])
words.append(len(m['edges']))
for e in m['edges']:
    words.extend([e['id'],e['a'],e['b'],len(e['points'])])
    for p in e['points']: words.extend([q(p['x']),q(p['y'])])
words.append(len(m['forbidden']))
for a in m['forbidden']: words.extend([q(a[k]) for k in ['x','y','w','h']])
words.extend([0,0,q(m['size']),q(m['size']),len(frames)])
for f in frames: words.extend([f['zone'],q(f['x']),q(f['y']),q(f['map_yaw'])])
words.extend([q(frames[1]['map_yaw']),len(headings)])
for h in headings: words.extend([h['node'],q(h['yaw'])])
crc=zlib.crc32(b''.join(struct.pack('<I',v & 0xffffffff) for v in words))
nodes=',\n        '.join('{%s, %s}'%(n['x'],n['y']) for n in m['nodes'])
roads=[]
for e in m['edges']:
    points=', '.join('{%s, %s}'%(p['x'],p['y']) for p in e['points'])
    roads.append('{.id=%s, .a=%s, .b=%s, .count=%s, .points={%s}}'%(e['id'],e['a'],e['b'],len(e['points']),points))
areas=',\n        '.join('{%s}'%(', '.join(str(a[k]) for k in ['x','y','w','h'])) for a in m['forbidden'])
source='''/**
 * @file
 * @brief 智能搬运赛场的固化路网 地图校验和里程计坐标转换
 * @note 本文件由地图生成脚本根据共享场景数据生成
 */
#include "field_map.h"
#include <stddef.h>

/** @brief 固定地图坐标系下的赛场路网 所有坐标和尺寸均以毫米表示 */
static const nav_map_t map = {
    /* 节点下标供路段端点和任务阶段引用 */
    .nodes={
        %s
    },
    .road_count=%s, .area_count=%s,
    /* 路段编号对外返回 折线按起点到终点的顺序排列 */
    .roads={
        %s
    },
    /* 静态禁行矩形依次记录起点横坐标 纵坐标 横向尺寸和纵向尺寸 */
    .areas={
        %s
    }
};

/** @brief 返回供规划器查询的只读地图 */
const nav_map_t *field_map_get(void) { return &map; }

/** @brief 返回包含场界 出发区坐标定义和工位航向的地图 CRC32 */
uint32_t field_map_checksum(void) { return 0x%08XU; }

/** @brief 将一号或二号启停区映射到对应的接入节点 */
bool field_map_get_start_node(uint8_t zone, int *node) {
    if (node == NULL || (zone != 1U && zone != 2U)) return false;
    *node = zone == 1U ? FIELD_NODE_START_1 : FIELD_NODE_START_2;
    return true;
}
'''%(nodes,len(m['edges']),len(m['forbidden']),',\n        '.join(roads),areas,crc)
frame_rows=',\n    '.join('{{%s, %s}, %s}'%(f['x'],f['y'],f['map_yaw']) for f in frames)
source=source.replace('#include <stddef.h>', '#include <stddef.h>\n#include <math.h>\n\n/** @brief 两个启停区中心和初始车头在固定地图中的航向 */\n/* 两区各自以停车位为原点 坐标轴沿用 2 区的出发方向 */\nstatic const nav_start_frame_t frames[2] = {\n    '+frame_rows+'\n};')
source=source.replace('static const nav_map_t map = {', 'static const nav_map_t map = {\n    /* 固定地图场界按最小横纵坐标和对应轴长记录 */\n    .bounds={0, 0, %s, %s},'%(m['size'],m['size']))
source+=r'''

/** @brief 按一号或二号启停区读取坐标系原点和朝向 */
bool field_map_get_frame(uint8_t zone, nav_start_frame_t *out) {
    if (out==NULL || zone<1U || zone>2U) return false;
    *out=frames[zone-1U];return true;
}

/** @brief 先减去地图中的出发原点 再旋转到里程计坐标轴 */
bool field_map_to_odom(uint8_t zone, nav_point_t point, nav_point_t *out) {
    nav_start_frame_t frame;
    if (out==NULL || !isfinite(point.x) || !isfinite(point.y) || !field_map_get_frame(zone,&frame)) return false;
    *out=(nav_point_t){point.y-frame.origin.y,frame.origin.x-point.x};
    return isfinite(out->x) && isfinite(out->y);
}

/** @brief 将里程计坐标旋回地图轴 再加上地图中的出发原点 */
bool field_map_to_fixed(uint8_t zone, nav_point_t point, nav_point_t *out) {
    nav_start_frame_t frame;
    if (out==NULL || !isfinite(point.x) || !isfinite(point.y) || !field_map_get_frame(zone,&frame)) return false;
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
'''
source+='\n/** @brief 停车位车头相对共用里程计 X 轴的航向 */\ndouble field_map_start_heading(uint8_t zone) {\n    nav_start_frame_t frame;\n    return field_map_get_frame(zone,&frame)?nav_wrap_heading(frame.map_yaw-frames[1].map_yaw):0.0;\n}\n'
source+='\n/** @brief 工位共用目标航向 回库使用对应停车位的起始航向 */\ndouble field_map_target_heading(int node, double incoming_yaw) {\n    switch(node) {\n'
for h in headings: source+='    case %s: return %s;\n'%(h['node'],h['yaw'])
source+='    case FIELD_NODE_START_1: return field_map_start_heading(1U);\n    case FIELD_NODE_START_2: return field_map_start_heading(2U);\n    case FIELD_NODE_QR: return 0.0;\n    default: return incoming_yaw;\n    }\n}\n'
args.output.parent.mkdir(parents=True,exist_ok=True)
args.output.write_text(source,encoding='utf-8')
print('Map CRC32 %08X (%d,%d)'%(crc,crc>>16,crc&65535))
