/**
 * @file
 * @brief 障碍场景接收校验 后台分段航向规划和动作预览
 */
#include "navigation_service.h"
#include "arm_service.h"
#include "field_map.h"
#include "board_arm_config.h"
#include "chassis_service.h"
#include "board_chassis_config.h"
#include "cmsis_os2.h"
#include <math.h>
#include <string.h>

static osMutexId_t mutex; /* 保护共享状态和已发布的规划结果 */

/* 分别保存上传中 已提交和规划任务正在使用的场景 */
static nav_scene_header_t receiving, active, work_header;
static nav_obstacle_t rx_obstacles[NAV_MAX_OBSTACLES], active_obstacles[NAV_MAX_OBSTACLES], work_obstacles[NAV_MAX_OBSTACLES];

/* 工作区由规划任务计算 发布区供查询接口读取 */
static double work_heading; /* 本阶段出发航向 首段使用场景航向 后续阶段沿用前一阶段目标航向 */
static nav_map_t work_map; /* 任务私有里程计地图 只由规划任务构建和读取 */
static nav_stage_result_t work_stages[NAV_MAX_STAGES], published_stages[NAV_MAX_STAGES];
static nav_service_status_t status;
static uint64_t received_mask; /* 每一位表示对应索引的障碍已经收到 */

/* 代次用于阻止已经被取消或替换的任务写回结果 */
static uint32_t generation, last_rx_ms, job_ms, committed_crc, work_generation = UINT32_MAX;
static uint8_t mode, target, work_mode, work_target, work_index;
static bool committed, requested;

/* 执行器从已发布的规划逐页取动作 只保存进度和底盘动作序号 */
static nav_run_status_t run;
static uint32_t run_step_ms, run_sequence;
static uint8_t run_consumed;
enum { RUN_ARM_TIMEOUT_MS=10000U, RUN_ACCEPT_TIMEOUT_MS=1000U };

/** @brief 到达配置工位后启动对应的机械臂动作 */
static const struct {
    int node;
    arm_action_t action;
} arm_stations[] = ARM_STATIONS;

static bool run_active(void) {
    return run.state==NAV_RUN_ARMING || run.state==NAV_RUN_DISPATCH ||
           run.state==NAV_RUN_WAIT || run.state==NAV_RUN_WAIT_ARM;
}

/** @brief 获取导航服务互斥锁 */
static bool lock(void) { return mutex != NULL && osMutexAcquire(mutex, osWaitForever) == osOK; }
/** @brief 释放导航服务互斥锁 */
static void unlock(void) { (void)osMutexRelease(mutex); }

/** @brief 检查底盘是否已失能且停车流程已经结束 */
static bool stationary(void) {
    chassis_status_t s;
    return chassis_get_status(&s) == PLATFORM_ERR_OK && s.mode == CHASSIS_DISARMED &&
           s.phase == CHASSIS_MOTION_IDLE && !s.shutdown_pending;
}

/** @brief 检查数值有限且位于闭区间内 */
static bool range(double value, double lo, double hi) { return isfinite(value) && value >= lo && value <= hi; }
/** @brief 校验车体外形 安全余量和航向范围 */
static bool valid_robot(nav_robot_t r) {
    return range(r.length,100,500) && range(r.width,100,500) && range(r.margin,0,100) && range(r.yaw,-180,180);
}
/**
 * @brief 检查圆形障碍是否完整落在所选启停区的里程计场界内
 * @param zone 上传场景绑定的启停区编号
 * @param o 里程计坐标系下的圆形障碍
 * @return 半径和圆心均满足场界条件时返回真
 */
static bool valid_obstacle(uint8_t zone, nav_obstacle_t o) {
    nav_area_t b;
    return field_map_odom_bounds(zone,&b) && range(o.r,5,200) &&
        range(o.x,b.x+o.r,b.x+b.w-o.r) && range(o.y,b.y+o.r,b.y+b.h-o.r);
}
/** @brief 比较重复上传的场景头部是否与原请求一致 */
static bool equal_header(const nav_scene_header_t *a, const nav_scene_header_t *b) {
    return a->scene_id==b->scene_id && a->map_checksum==b->map_checksum && a->zone==b->zone && a->coordinate_frame==b->coordinate_frame &&
           a->obstacle_count==b->obstacle_count && a->robot.length==b->robot.length &&
           a->robot.width==b->robot.width && a->robot.margin==b->robot.margin && a->robot.yaw==b->robot.yaw;
}
/** @brief 持锁记录错误并作废当前场景及规划结果 */
static void fail(nav_error_t error) {
    generation++;
    status.state=NAV_ERROR;status.error=error;status.results_valid=false;committed=false;
}

/**
 * @brief 按小端字节顺序累积一个三十二位字段的校验值
 * @param crc 当前校验累积值
 * @param word 待写入校验的字段
 * @return 累积完成后的校验值
 */
static uint32_t crc_word(uint32_t crc, uint32_t word) {
    for (unsigned byte=0;byte<4;byte++) {
        crc ^= word & 0xffU;word >>= 8;
        for (unsigned bit=0;bit<8;bit++) crc=(crc>>1)^((crc&1U)?0xedb88320U:0U);
    }
    return crc;
}
/** @brief 将有符号数值量化到千分之一后编码为三十二位字段 */
static uint32_t scaled(double value) { return (uint32_t)(int32_t)llround(value*1000.0); }

/** @brief 依次纳入协议版本 场景头部和每个障碍的索引及参数 */
uint32_t nav_service_scene_checksum(const nav_scene_header_t *h, const nav_obstacle_t *obs) {
    if (h==NULL || h->obstacle_count>NAV_MAX_OBSTACLES || (h->obstacle_count && obs==NULL)) return 0U;
    uint32_t crc=0xffffffffU;
    const uint32_t header[]={NAV_PROTOCOL_VERSION,h->scene_id,h->map_checksum,h->zone,h->coordinate_frame,h->obstacle_count,
        scaled(h->robot.length),scaled(h->robot.width),scaled(h->robot.margin),scaled(h->robot.yaw)};
    for (unsigned i=0;i<sizeof header/sizeof header[0];i++) crc=crc_word(crc,header[i]);
    for (unsigned i=0;i<h->obstacle_count;i++) {
        crc=crc_word(crc,i);crc=crc_word(crc,scaled(obs[i].x));crc=crc_word(crc,scaled(obs[i].y));crc=crc_word(crc,scaled(obs[i].r));
    }
    return crc ^ 0xffffffffU;
}

/** @brief 创建支持优先级继承的导航互斥锁 */
platform_err_t nav_service_init(void) {
    if (mutex!=NULL) return PLATFORM_ERR_ALREADY_INIT;
    const osMutexAttr_t attr={.name="navigation",.attr_bits=osMutexPrioInherit};
    mutex=osMutexNew(&attr);
    return mutex!=NULL?PLATFORM_ERR_OK:PLATFORM_ERR_NO_MEMORY;
}

/** @brief 验证地图版本和里程计坐标系并打开障碍上传窗口 */
platform_err_t nav_service_begin(const nav_scene_header_t *h, uint32_t now) {
    if (h==NULL || h->scene_id==0 || h->scene_id>999999999U || (h->zone!=1 && h->zone!=2) ||
        h->coordinate_frame!=NAV_COORD_ODOM || h->obstacle_count>NAV_MAX_OBSTACLES || !valid_robot(h->robot)) return PLATFORM_ERR_PARAM;
    if (h->map_checksum!=field_map_checksum()) return PLATFORM_ERR_PARAM;
    if (!stationary()) return PLATFORM_ERR_BUSY;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (status.state==NAV_RUNNING || run_active()) { unlock();return PLATFORM_ERR_BUSY; }
    /* 同一场景的重发保留已接收的障碍 */
    if (status.state==NAV_RECEIVING && h->scene_id==receiving.scene_id) {
        if (!equal_header(h,&receiving)) { fail(NAV_E_INPUT);unlock();return PLATFORM_ERR_PARAM; }
        last_rx_ms=now;unlock();return PLATFORM_ERR_OK;
    }
    generation++;receiving=*h;received_mask=0;last_rx_ms=now;requested=false;
    status=(nav_service_status_t){.scene_id=h->scene_id,.state=NAV_RECEIVING};
    unlock();return PLATFORM_ERR_OK;
}

/** @brief 接收索引对应的障碍并刷新上传空闲计时 */
platform_err_t nav_service_put_obstacle(uint32_t id, uint8_t index, const nav_obstacle_t *o, uint32_t now) {
    if (o==NULL) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (status.state!=NAV_RECEIVING || id!=receiving.scene_id || index>=receiving.obstacle_count) { unlock();return PLATFORM_ERR_PARAM; }
    if (!valid_obstacle(receiving.zone,*o)) { unlock();return PLATFORM_ERR_PARAM; }
    if ((uint32_t)(now-last_rx_ms)>=NAV_UPLOAD_TIMEOUT_MS) { fail(NAV_E_TIMEOUT);unlock();return PLATFORM_ERR_TIMEOUT; }
    const uint64_t bit=UINT64_C(1)<<index;
    /* 允许同一记录重发 同一索引出现不同数据则判为错误 */
    if ((received_mask&bit) && (rx_obstacles[index].x!=o->x || rx_obstacles[index].y!=o->y || rx_obstacles[index].r!=o->r)) {
        fail(NAV_E_INPUT);unlock();return PLATFORM_ERR_PARAM;
    }
    rx_obstacles[index]=*o;received_mask|=bit;last_rx_ms=now;
    unlock();return PLATFORM_ERR_OK;
}

/** @brief 验证数据完整性并把上传快照转为已提交场景 */
platform_err_t nav_service_commit(uint32_t id, uint32_t checksum, uint32_t now) {
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (status.scene_id==id && committed && active.scene_id==id && committed_crc==checksum && status.state!=NAV_RECEIVING) { unlock();return PLATFORM_ERR_OK; }
    if (status.state!=NAV_RECEIVING || id!=receiving.scene_id) { unlock();return PLATFORM_ERR_PARAM; }
    if ((uint32_t)(now-last_rx_ms)>=NAV_UPLOAD_TIMEOUT_MS) { fail(NAV_E_TIMEOUT);unlock();return PLATFORM_ERR_TIMEOUT; }
    /* 六十四条障碍时所有位均需置位 */
    const uint64_t full=receiving.obstacle_count==64?UINT64_MAX:(UINT64_C(1)<<receiving.obstacle_count)-1;
    if (received_mask!=full) { status.error=NAV_E_INCOMPLETE;unlock();return PLATFORM_ERR_PARAM; }
    if (checksum!=nav_service_scene_checksum(&receiving,rx_obstacles)) { fail(NAV_E_CHECKSUM);unlock();return PLATFORM_ERR_PARAM; }
    active=receiving;memcpy(active_obstacles,rx_obstacles,active.obstacle_count*sizeof active_obstacles[0]);
    committed=true;committed_crc=checksum;requested=false;status.state=NAV_READY;status.error=NAV_E_NONE;
    unlock();return PLATFORM_ERR_OK;
}

/** @brief 记录规划任务参数和开始时间 由导航任务后台计算 */
platform_err_t nav_service_request_plan(uint32_t id, uint8_t requested_mode, uint8_t requested_target, uint32_t now) {
    if (requested_mode>1 || requested_target>=NAV_NODES) return PLATFORM_ERR_PARAM;
    if (!stationary()) return PLATFORM_ERR_BUSY;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (run_active()) { unlock();return PLATFORM_ERR_BUSY; }
    if (!committed || active.scene_id!=id || status.scene_id!=id || status.state==NAV_RECEIVING || status.state==NAV_CANCELLED) { unlock();return PLATFORM_ERR_PARAM; }
    if (requested) {
        const bool same=mode==requested_mode && target==requested_target;
        unlock();return same?PLATFORM_ERR_OK:PLATFORM_ERR_PARAM;
    }
    if (status.state!=NAV_READY) { unlock();return PLATFORM_ERR_BUSY; }
    generation++;mode=requested_mode;target=requested_target;requested=true;job_ms=now;
    status.state=NAV_RUNNING;status.error=NAV_E_NONE;status.completed=0;status.total=mode?8:1;status.failed_mask=0;status.results_valid=false;
    unlock();return PLATFORM_ERR_OK;
}

/** @brief 持锁复制指定场景的状态快照 */
platform_err_t nav_service_get_status(uint32_t id, nav_service_status_t *out) {
    if (out==NULL) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id==0 || status.scene_id!=id) { unlock();return PLATFORM_ERR_PARAM; }
    *out=status;unlock();return PLATFORM_ERR_OK;
}

/** @brief 将指定阶段和航向下的封锁位图转换为地图路段编号 */
platform_err_t nav_service_get_blocked(uint32_t id, uint8_t index, uint8_t phase, int ids[NAV_MAX_ROADS], uint8_t *count) {
    if (ids==NULL || count==NULL || index>=NAV_MAX_STAGES || phase>1U) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id!=status.scene_id || !status.results_valid || index>=status.total) { unlock();return PLATFORM_ERR_BUSY; }
    const nav_map_t *map=field_map_get();*count=0;
    for (int i=0;i<map->road_count;i++) if ((published_stages[index].plan.blocked[phase] & (UINT32_C(1)<<i))!=0U) ids[(*count)++]=map->roads[i].id;
    unlock();return PLATFORM_ERR_OK;
}

/** @brief 按阶段索引读取发布区中的路径结果 */
platform_err_t nav_service_get_stage(uint32_t id, uint8_t index, nav_stage_result_t *out) {
    if (out==NULL || index>=NAV_MAX_STAGES) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id!=status.scene_id || !status.results_valid || index>=status.total) { unlock();return PLATFORM_ERR_BUSY; }
    *out=published_stages[index];unlock();return PLATFORM_ERR_OK;
}

/**
 * @brief 按路径中的带符号编号从只读地图查找路段
 * @param signed_id 正负号表示路径遍历方向的路段编号
 * @return 找到时返回对应路段 找不到时返回空指针
 */
static const nav_road_t *find_road(int signed_id) {
    const nav_map_t *m=field_map_get();const int id=signed_id<0?-signed_id:signed_id;
    for (int i=0;i<m->road_count;i++) if (m->roads[i].id==id) return &m->roads[i];
    return NULL;
}

/** @brief 持锁取得阶段和出发区快照 再分页生成该阶段的里程计折线点 */
platform_err_t nav_service_get_points(uint32_t id, uint8_t index, uint16_t offset,
    nav_point_t points[NAV_POINT_CHUNK], uint16_t *total, uint8_t *count) {
    if (points==NULL || total==NULL || count==NULL || index>=NAV_MAX_STAGES) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id!=status.scene_id || !status.results_valid || index>=status.total) { unlock();return PLATFORM_ERR_BUSY; }
    const nav_stage_result_t stage=published_stages[index];const uint8_t zone=active.zone;
    unlock();
    *total=0;*count=0;
    /* 无路径时允许查询首页以回报空点列 */
    if (!stage.plan.route.ok) return offset==0U?PLATFORM_ERR_OK:PLATFORM_ERR_PARAM;
    /* 单独计入路径起点 后续每段跳过与前段共用的端点 */
    uint16_t length=1U;
    for (int i=0;i<stage.plan.route.count;i++) {
        const nav_road_t *e=find_road(stage.plan.route.edges[i]);
        if (e==NULL) return PLATFORM_ERR_GENERAL;
        length+=(uint16_t)(e->count-1);
    }
    if (length>NAV_MAX_ROUTE_POINTS || offset>=length) return PLATFORM_ERR_PARAM;
    *total=length;
    uint16_t cursor=0U;
    if (offset==0U) {
        (void)field_map_to_odom(zone,field_map_get()->nodes[stage.from],&points[(*count)++]);
    }
    /* 按路段方向展开折线 跳过指定偏移前的路径点 */
    for (int i=0;i<stage.plan.route.count && *count<NAV_POINT_CHUNK;i++) {
        const int signed_id=stage.plan.route.edges[i];const nav_road_t *e=find_road(signed_id);
        for (int j=1;j<e->count && *count<NAV_POINT_CHUNK;j++) {
            cursor++;
            if (cursor<offset) continue;
            const int at=signed_id>0?j:e->count-1-j;
            (void)field_map_to_odom(zone,e->points[at],&points[(*count)++]);
        }
    }
    return PLATFORM_ERR_OK;
}

/** @brief 推进动作索引 仅把当前页内的动作写入输出数组 */
static void collect_action(uint16_t *cursor, uint16_t offset, nav_action_t value,
    nav_action_t actions[NAV_ACTION_CHUNK], uint8_t *count) {
    if (*cursor>=offset && *count<NAV_ACTION_CHUNK) actions[(*count)++]=value;
    (*cursor)++;
}

/** @brief 在导航锁下按顺序生成一页动作 */
static platform_err_t stage_actions(uint8_t index, uint16_t offset,
    nav_action_t actions[NAV_ACTION_CHUNK], uint16_t *total, uint8_t *count) {
    const nav_stage_result_t stage=published_stages[index];const uint8_t zone=active.zone;
    const bool returning = index > 0U && index + 1U == status.total;
    *total=0U;*count=0U;
    if (!stage.plan.route.ok) return offset==0U?PLATFORM_ERR_OK:PLATFORM_ERR_PARAM;
    /* 首段出库或完整任务末段回库各增加一次移动 */
    const bool departure = index == 0U;
    uint16_t length = departure || returning ? 2U : 1U;
    for (int i=0;i<stage.plan.route.count;i++) {
        const nav_road_t *e=find_road(stage.plan.route.edges[i]);
        if (!e) return PLATFORM_ERR_GENERAL;
        length+=(uint16_t)(e->count-1);
    }
    *total=length+(stage.plan.turn_index>=0?1U:0U);
    if (*total>NAV_MAX_ACTIONS || offset>=*total) return PLATFORM_ERR_PARAM;
    uint16_t cursor=0U;nav_action_t action;
    if (departure) {
        action.type = NAV_ACTION_MOVE;
        action.yaw = stage.plan.start_yaw;
        (void)field_map_to_odom(zone, field_map_get()->nodes[stage.from], &action.point);
        collect_action(&cursor, offset, action, actions, count);
        if (stage.plan.turn_index == 0) {
            action.type = NAV_ACTION_TURN;
            action.yaw = stage.plan.target_yaw;
            collect_action(&cursor, offset, action, actions, count);
        }
    }
    for (int i=0;i<stage.plan.route.count;i++) {
        const int signed_id=stage.plan.route.edges[i];const nav_road_t *e=find_road(signed_id);
        for (int j=1;j<e->count;j++) {
            /* 调向前保持出发航向 调向之后的移动使用目标航向 */
            action.type=NAV_ACTION_MOVE;
            action.yaw=stage.plan.turn_index>=0 && i>=stage.plan.turn_index?stage.plan.target_yaw:stage.plan.start_yaw;
            (void)field_map_to_odom(zone,e->points[signed_id>0?j:e->count-1-j],&action.point);
            collect_action(&cursor,offset,action,actions,count);
            if (*count==NAV_ACTION_CHUNK) return PLATFORM_ERR_OK;
        }
        if (i+1==stage.plan.turn_index) {
            /* 原地调向沿用本条路段最后一个移动终点的位置 */
            action.type=NAV_ACTION_TURN;action.yaw=stage.plan.target_yaw;
            collect_action(&cursor,offset,action,actions,count);
            if (*count==NAV_ACTION_CHUNK) return PLATFORM_ERR_OK;
        }
    }
    action.yaw = stage.plan.target_yaw;
    if (returning) {
        /* 已到接入点 保持航向回到启停区中心 即里程计原点 */
        action.type = NAV_ACTION_MOVE;
        action.point = (nav_point_t){0.0, 0.0};
        collect_action(&cursor, offset, action, actions, count);
    } else {
        (void)field_map_to_odom(zone, field_map_get()->nodes[stage.to], &action.point);
    }
    action.type = NAV_ACTION_ARRIVE;
    collect_action(&cursor,offset,action,actions,count);
    return PLATFORM_ERR_OK;
}

platform_err_t nav_service_get_actions(uint32_t id, uint8_t index, uint16_t offset,
    nav_action_t actions[NAV_ACTION_CHUNK], uint16_t *total, uint8_t *count) {
    if (!actions || !total || !count || index>=NAV_MAX_STAGES) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id!=status.scene_id || !status.results_valid || index>=status.total) { unlock();return PLATFORM_ERR_BUSY; }
    const platform_err_t result=stage_actions(index,offset,actions,total,count);
    unlock();
    return result;
}

static bool at_parking(const chassis_status_t *chassis) {
    const double yaw=published_stages[0].plan.start_yaw;
    return fabs(nav_wrap_heading(yaw-field_map_start_heading(active.zone)))<=0.5 &&
           hypotf(chassis->pose.x_mm,chassis->pose.y_mm)<=3.0f &&
           fabs(nav_wrap_heading(chassis->pose.yaw_deg-yaw))<=1.0;
}

platform_err_t nav_service_start_run(uint32_t id, uint32_t now) {
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (run.scene_id==id && id!=0U) {
        const bool accepted=run_active() || run.state==NAV_RUN_DONE;
        unlock();
        return accepted?PLATFORM_ERR_OK:PLATFORM_ERR_FAIL;
    }
    if (run_active() || arm_service_is_busy()) { unlock();return PLATFORM_ERR_BUSY; }
    if (!status.results_valid || status.state!=NAV_DONE || status.scene_id!=id) {
        unlock();
        return PLATFORM_ERR_PARAM;
    }
    chassis_status_t chassis;
    platform_err_t result=chassis_get_status(&chassis);
    if (result==PLATFORM_ERR_OK) {
        if (chassis.mode!=CHASSIS_DISARMED || chassis.phase!=CHASSIS_MOTION_IDLE || chassis.shutdown_pending) {
            result=PLATFORM_ERR_BUSY;
        } else if (!chassis.odom_valid || !chassis.world_pose_set || chassis.last_error!=PLATFORM_ERR_OK || !at_parking(&chassis)) {
            result=PLATFORM_ERR_FAIL;
        } else {
            result=chassis_arm();
        }
    }
    if (result==PLATFORM_ERR_OK) {
        run=(nav_run_status_t){.scene_id=id,.state=NAV_RUN_ARMING,.total=status.total};
        run_step_ms=now;
    }
    unlock();
    return result;
}

platform_err_t nav_service_get_run(uint32_t id, nav_run_status_t *out) {
    if (!out) return PLATFORM_ERR_PARAM;
    if (!lock()) return PLATFORM_ERR_NOT_INITIALIZED;
    if (id==0U || run.scene_id!=id) { unlock();return PLATFORM_ERR_PARAM; }
    *out=run;
    unlock();
    return PLATFORM_ERR_OK;
}

static void finish_run(nav_run_state_t state, platform_err_t error) {
    if (state!=NAV_RUN_DONE) {
        if (run.state==NAV_RUN_WAIT_ARM) arm_service_stop();
        (void)chassis_stop();
    }
    run.state=state;
    run.error=error;
}

static void advance_run_stage(void)
{
    ++run.stage;
    run.action = 0U;
    if (run.stage == run.total) finish_run(NAV_RUN_DONE, PLATFORM_ERR_OK);
    else run.state = NAV_RUN_DISPATCH;
}

/** @brief 当前段完成后按工位表决定是否等候机械臂 */
static void arrive_at_station(void)
{
    const int node = published_stages[run.stage].to;
    for (unsigned i = 0; i < sizeof(arm_stations) / sizeof(arm_stations[0]); ++i) {
        if (arm_stations[i].node != node || arm_stations[i].action == ARM_ACTION_NONE) continue;
        const platform_err_t result = arm_service_start(arm_stations[i].action);
        if (result == PLATFORM_ERR_OK) run.state = NAV_RUN_WAIT_ARM;
        else finish_run(NAV_RUN_ERROR, result);
        return;
    }
    advance_run_stage();
}

static void wait_for_arm(void)
{
    arm_status_t arm;
    const platform_err_t result = arm_service_get_state(&arm);
    if (result != PLATFORM_ERR_OK) finish_run(NAV_RUN_ERROR, result);
    else if (arm.error != PLATFORM_ERR_OK) finish_run(NAV_RUN_ERROR, arm.error);
    else if (arm.phase == ARM_DONE) advance_run_stage();
    else if (arm.phase != ARM_RUNNING) finish_run(NAV_RUN_ERROR, PLATFORM_ERR_FAIL);
}

static void dispatch_run_action(const chassis_status_t *chassis, uint32_t now) {
    nav_action_t page[NAV_ACTION_CHUNK];
    uint16_t total;
    uint8_t count;
    const platform_err_t result=stage_actions(run.stage,run.action,page,&total,&count);
    if (result!=PLATFORM_ERR_OK || !count) {
        finish_run(NAV_RUN_ERROR,result!=PLATFORM_ERR_OK?result:PLATFORM_ERR_FAIL);
        return;
    }
    const nav_action_t *move=&page[0];
    if (move->type==NAV_ACTION_ARRIVE) {
        arrive_at_station();
        return;
    }
    if (move->type!=NAV_ACTION_MOVE) {
        finish_run(NAV_RUN_ERROR,PLATFORM_ERR_FAIL);
        return;
    }
    const bool turn=count>1U && page[1].type==NAV_ACTION_TURN;
    const float x=(float)move->point.x, y=(float)move->point.y;
    const platform_err_t submitted=chassis_follow_segment(x,y,(float)move->yaw,turn,turn?(float)page[1].yaw:0.0f);
    if (submitted!=PLATFORM_ERR_OK) {
        finish_run(NAV_RUN_ERROR,submitted);
        return;
    }
    run_consumed=turn?2U:1U;
    run_sequence=chassis->action_sequence;
    run_step_ms=now;
    run.state=NAV_RUN_WAIT;
}

static void process_run(uint32_t now) {
    chassis_status_t chassis;
    const platform_err_t result=chassis_get_status(&chassis);
    if (result!=PLATFORM_ERR_OK) { finish_run(NAV_RUN_ERROR,result);return; }
    if (chassis.mode==CHASSIS_FAULT || chassis.shutdown_pending || !chassis.odom_valid ||
        !chassis.world_pose_set || chassis.last_error!=PLATFORM_ERR_OK) {
        finish_run(NAV_RUN_ERROR,chassis.last_error!=PLATFORM_ERR_OK?chassis.last_error:PLATFORM_ERR_FAIL);
        return;
    }
    if (run.state==NAV_RUN_ARMING) {
        if (chassis.mode==CHASSIS_READY) {
            if (at_parking(&chassis)) run.state=NAV_RUN_DISPATCH;
            else finish_run(NAV_RUN_ERROR,PLATFORM_ERR_FAIL);
        } else if (now-run_step_ms>=RUN_ARM_TIMEOUT_MS) finish_run(NAV_RUN_ERROR,PLATFORM_ERR_TIMEOUT);
        return;
    }
    if (chassis.mode!=CHASSIS_READY || chassis.action==CHASSIS_ACTION_CANCELLED ||
        chassis.action==CHASSIS_ACTION_FAULT) {
        finish_run(NAV_RUN_ERROR,PLATFORM_ERR_FAIL);
        return;
    }
    if (run.state==NAV_RUN_WAIT_ARM) {
        wait_for_arm();
    } else if (run.state==NAV_RUN_DISPATCH) {
        dispatch_run_action(&chassis,now);
    } else if (chassis.action_sequence!=run_sequence && chassis.action==CHASSIS_ACTION_DONE) {
        run.action+=run_consumed;
        run.state=NAV_RUN_DISPATCH;
    } else if (now-run_step_ms>=CHASSIS_ACTION_TIMEOUT_MS+RUN_ACCEPT_TIMEOUT_MS ||
        (chassis.action_sequence==run_sequence && now-run_step_ms>=RUN_ACCEPT_TIMEOUT_MS)) {
        finish_run(NAV_RUN_ERROR,PLATFORM_ERR_TIMEOUT);
    }
}

/** @brief 递增任务代次并记录取消状态 */
void nav_service_cancel(nav_error_t reason) {
    if (!lock()) return;
    if (run_active()) finish_run(NAV_RUN_CANCELLED,PLATFORM_ERR_OK);
    generation++;committed=false;requested=false;received_mask=0;
    if (status.state!=NAV_IDLE) { status.state=NAV_CANCELLED;status.error=reason;status.results_valid=false; }
    unlock();
}

/** @brief 判断上传或规划是否仍在进行 */
bool nav_service_is_busy(void) {
    if (!lock()) return false;
    const bool busy=status.state==NAV_RUNNING || status.state==NAV_RECEIVING || run_active();
    unlock();return busy;
}

/** @brief 检查场景状态并逐次推进后台规划 */
void nav_service_process(uint32_t now) {
    const bool stopped=stationary();
    if (!lock()) return;
    if (run_active()) { process_run(now);unlock();return; }
    if ((status.state==NAV_RECEIVING || status.state==NAV_READY || status.state==NAV_RUNNING) && !stopped) { fail(NAV_E_NOT_STATIC);unlock();return; }
    if (status.state==NAV_RECEIVING && (uint32_t)(now-last_rx_ms)>=NAV_UPLOAD_TIMEOUT_MS) { fail(NAV_E_TIMEOUT);unlock();return; }
    if (status.state!=NAV_RUNNING) { unlock();return; }
    if ((uint32_t)(now-job_ms)>=NAV_JOB_TIMEOUT_MS) { fail(NAV_E_TIMEOUT);unlock();return; }
    const uint32_t epoch=generation;
    if (work_generation!=epoch) {
        /* 新任务先复制已提交场景 再释放互斥锁转换地图 */
        work_header=active;memcpy(work_obstacles,active_obstacles,active.obstacle_count*sizeof active_obstacles[0]);
        work_mode=mode;work_target=target;work_index=0;work_generation=epoch;work_heading=active.robot.yaw;
        unlock();
        /* 将固定地图转换到障碍和航向所属的里程计坐标系 */
        const bool ok=field_map_build_odom(work_header.zone,&work_map);
        if (!lock()) return;
        if (generation==epoch && status.state==NAV_RUNNING && !ok) fail(NAV_E_INPUT);
        unlock();return;
    }
    unlock();
    int start; (void)field_map_get_start_node(work_header.zone,&start);
    /* 完整任务按扫码和两轮搬运的路线划分八个阶段 */
    const int chain[9]={start,FIELD_NODE_QR,FIELD_NODE_RAW,FIELD_NODE_PROCESS,FIELD_NODE_STORAGE,
                       FIELD_NODE_RAW,FIELD_NODE_PROCESS,FIELD_NODE_STORAGE,start};
    nav_stage_result_t stage={.from=work_mode?chain[work_index]:start,.to=work_mode?chain[work_index+1]:work_target};
    /* 根据工位要求选定阶段终点航向 再规划调向前后的路段 */
    const double target_heading=field_map_target_heading(stage.to,work_heading);
    const bool turn_at_start=work_index==0U && work_header.zone==1U && stage.to==FIELD_NODE_QR;
    const bool valid=nav_plan_next_turn(&work_map,&work_header.robot,work_obstacles,work_header.obstacle_count,
        stage.from,stage.to,work_heading,target_heading,turn_at_start,&stage.plan);
    if (!lock()) return;
    /* 计算期间任务可能已被取消 发布前复核任务代次 */
    if (generation!=epoch || status.state!=NAV_RUNNING) { unlock();return; }
    if (!valid) { fail(NAV_E_INPUT);unlock();return; }
    work_heading=target_heading;
    work_stages[work_index]=stage;
    if (!stage.plan.route.ok) status.failed_mask|=(uint8_t)(1U<<work_index);
    status.completed=++work_index;
    if (work_index==status.total) {
        /* 全部阶段计算结束后一起发布路线 调向和路段封锁信息 */
        memcpy(published_stages,work_stages,status.total*sizeof work_stages[0]);
        status.results_valid=true;status.state=status.failed_mask?NAV_ERROR:NAV_DONE;status.error=status.failed_mask?NAV_E_NO_PATH:NAV_E_NONE;
    }
    unlock();
}
