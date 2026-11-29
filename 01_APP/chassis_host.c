/**
 * @file
 * @brief 解析上位机帧并将命令提交到底盘服务
 */
#include "chassis_host.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "board_chassis_config.h"
#include "board_host_config.h"
#include "chassis_service.h"
#include "navigation_service.h"
#include "field_map.h"
#include "aux_motor_service.h"
#include "m8010_diag.h"
#include "board_zdt_config.h"
#include "cmsis_os2.h"
#include "host_uart_port.h"

#define HOST_FRAME_CAPACITY 256U
#define HOST_RX_BUDGET 192U
#define HOST_COORD_LIMIT 100000000L
#define HOST_TARGET_YAW_LIMIT 360000L

enum {
    HOST_LEGACY_TUNING_COUNT = 13,
    HOST_TUNING_COUNT = 0
#define CHASSIS_TUNING_FIELD(name, initial, min, max) + 1
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
};

static char incoming[HOST_FRAME_CAPACITY];
static size_t incoming_size;
static bool collecting, greeted, heartbeat_seen, host_controls_motion;
static uint32_t heartbeat_ms;

/** @brief 计算帧正文的 CRC16 CCITT 校验值 */
static uint16_t crc16(const char *body)
{
    uint16_t crc = 0xffffU;
    while (*body != '\0') {
        crc ^= (uint16_t)(uint8_t)*body++ << 8U;
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (uint16_t)((crc << 1U) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

static void drop_session(void)
{
    nav_service_cancel(NAV_E_SESSION);
    if(greeted||heartbeat_seen)aux_motor_stop_all();
    m8010_diag_stop();
    if (host_controls_motion && chassis_stop() == PLATFORM_ERR_OK) {
        host_controls_motion = false;
    }
    greeted = heartbeat_seen = false;
}

static void check_heartbeat(void)
{
    if (heartbeat_seen && HAL_GetTick() - heartbeat_ms >= BOARD_HOST_WATCHDOG_MS) {
        drop_session();
    }
}

static void reply(long id, const char *format, ...)
{
    char frame[HOST_FRAME_CAPACITY];
    const int prefix = snprintf(frame, sizeof frame, "@%ld ", id);
    va_list args;
    va_start(args, format);
    const int length = vsnprintf(frame + prefix, sizeof frame - (size_t)prefix, format, args);
    va_end(args);
    if (length < 0 || (size_t)(prefix + length) > sizeof frame - 7U) {
        drop_session();
        return;
    }
    const size_t end = (size_t)(prefix + length);
    const uint16_t checksum = crc16(frame + 1);
    (void)snprintf(frame + end, sizeof frame - end, "*%04X\n", (unsigned)checksum);
    if (!host_uart_write(frame, end + 6U)) {
        drop_session();
    }
}

static void reply_result(long id, platform_err_t result)
{
    if (id != 0L || result != PLATFORM_ERR_OK) {
        reply(id, result == PLATFORM_ERR_OK ? "OK" : "ERR %d", (int)result);
    }
}

static long wire_value(float value)
{
    return lroundf(fminf(999999936.0f, fmaxf(-999999936.0f, value * 1000.0f)));
}

static void reply_state(long id)
{
    chassis_status_t status;
    const platform_err_t result = chassis_get_status(&status);
    if (result != PLATFORM_ERR_OK) {
        reply_result(id, result);
        return;
    }
    reply(id, "STATE %d %d %d %d %lu %u %u %u %ld %ld %ld %ld %ld %ld",
          (int)status.mode, (int)status.phase, (int)status.action, (int)status.last_error,
          (unsigned long)status.odom_sequence, (unsigned)status.odom_valid,
          (unsigned)status.world_pose_set, (unsigned)status.shutdown_pending,
          wire_value(status.pose.x_mm), wire_value(status.pose.y_mm), wire_value(status.pose.yaw_deg),
          wire_value(status.velocity.vx_mm_s), wire_value(status.velocity.vy_mm_s),
          wire_value(status.velocity.wz_deg_s));
}

static void reply_fault_info(long id, const chassis_fault_snapshot_t *f)
{
    reply(id, "FAULTINFO 2 %lu %lu %u %d %u %u %u %u %lu %lu %u %u",
          (unsigned long)f->sequence, (unsigned long)f->time_ms, (unsigned)f->source,
          (int)f->error, (unsigned)f->mode, (unsigned)f->phase, (unsigned)f->slot,
          (unsigned)f->baseline_valid, (unsigned long)f->sample_dt_ms,
          (unsigned long)f->allowed_delta_counts, (unsigned)f->can_valid,
          (unsigned)CHASSIS_ODOM_MIN_WINDOW_MS);
}

/** @brief 分页读取冻结的故障证据；只读已发布内存，不访问CAN */
static void reply_fault_page(long id, uint32_t sequence, unsigned part)
{
    chassis_status_t s;
    const platform_err_t err = chassis_get_status(&s);
    if (err != PLATFORM_ERR_OK) { reply_result(id, err); return; }
    const chassis_fault_snapshot_t *f = &s.fault;
    if (!sequence || sequence != f->sequence) { reply_result(id, PLATFORM_ERR_BUSY); return; }
    if (part == 0U) {
        const core_can_diag_t *c = &f->can;
        reply(id,"FAULTDATA %lu 0 %u %u %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu",
              (unsigned long)sequence, (unsigned)c->started, (unsigned)c->faulted,
              (unsigned long)c->tx_ok_count, (unsigned long)c->tx_error_count,
              (unsigned long)c->arbitration_loss_count, (unsigned long)c->bus_error_count,
              (unsigned long)c->tx_timeout_count, (unsigned long)c->abort_timeout_count,
              (unsigned long)c->abort_error_count, (unsigned long)c->last_tsr,
              (unsigned long)c->last_tx_error_tsr, (unsigned long)c->last_tx_mailbox,
              (unsigned long)c->rx_count, (unsigned long)c->rx_overrun_count,
              (unsigned long)c->last_hal_error, (unsigned long)c->last_esr);
    } else {
        const chassis_fault_wheel_t *w = &f->wheels[part-1U];
        const uint64_t prev = (uint64_t)w->previous_raw, curr = (uint64_t)w->current_raw;
        reply(id,"FAULTDATA %lu %u %u %lu %lu %lu %lu %u %lu %u %lu %u %u %lu %lu %lu",
              (unsigned long)sequence, part, (unsigned)w->address,
              (unsigned long)(prev>>32), (unsigned long)(prev&UINT32_MAX),
              (unsigned long)(curr>>32), (unsigned long)(curr&UINT32_MAX),
              (unsigned)w->position_valid, (unsigned long)w->position_age_ms,
              (unsigned)w->flags_valid, (unsigned long)w->flags_age_ms,
              (unsigned)w->flags, (unsigned)w->faults, (unsigned long)w->position_sequence,
              (unsigned long)w->previous_ms, (unsigned long)w->current_ms);
    }
}

/** @brief 发送由底盘任务发布的四轮和航向诊断快照 */
static void reply_diagnostics(void)
{
    chassis_status_t status;
    if (chassis_get_status(&status) != PLATFORM_ERR_OK) {
        return;
    }
    char body[HOST_FRAME_CAPACITY - 10U];
    /* 状态超时字段为零表示运行中不轮询状态位 */
    int length = snprintf(body, sizeof body, "MOTORS %lu %u %d %u %u",
                          (unsigned long)status.diagnostics.time_ms, (unsigned)status.mode,
                          (int)status.last_error, CHASSIS_WHEEL_TIMEOUT_MS, 0U);
    if (length < 0 || (size_t)length >= sizeof body) {
        return;
    }
    for (unsigned i = 0U; i < CHASSIS_WHEEL_COUNT; ++i) {
        const chassis_wheel_diagnostic_t *wheel = &status.diagnostics.wheels[i];
        const size_t remaining = sizeof body - (size_t)length;
        const int added = snprintf(body + length, remaining, " %u %lu %lu %u %u %u %u %u",
                                   (unsigned)wheel->address, (unsigned long)wheel->position_age_ms,
                                   (unsigned long)wheel->flags_age_ms, (unsigned)wheel->flags,
                                   (unsigned)wheel->faults, (unsigned)wheel->latched_flags,
                                   (unsigned)wheel->latched_faults, (unsigned)wheel->events);
        if (added < 0 || (size_t)added >= remaining) {
            return;
        }
        length += added;
    }
    reply(0L, "ARMINFO %u %u %u %d", (unsigned)status.mode, (unsigned)status.arm_confirmed_mask,
          (unsigned)status.arm_failed_slot, (int)status.last_error);
    reply(0L, "%s", body);
    reply(0L, "HEADING %u %lu %ld", (unsigned)status.diagnostics.imu_yaw_aligned,
          (unsigned long)status.diagnostics.imu_yaw_age_ms,
          wire_value(status.diagnostics.imu_yaw_deg));
    reply_fault_info(0L, &status.fault);
}

/** @brief 逐项编码参数列表 保留旧版字段顺序 */
static void reply_parameters(long id, const char *verb, const long *values, size_t count)
{
    char body[HOST_FRAME_CAPACITY - 17U];
    size_t offset = strlen(verb);
    memcpy(body, verb, offset + 1U);
    for (size_t i = 0U; i < count; ++i) {
        const size_t remaining = sizeof body - offset;
        const int length = snprintf(body + offset, remaining, " %ld", values[i]);
        if (length < 0 || (size_t)length >= remaining) {
            reply_result(id, PLATFORM_ERR_NO_RESOURCE);
            return;
        }
        offset += (size_t)length;
    }
    reply(id, "%s", body);
}

static void reply_tuning(long id, bool extended)
{
    chassis_tuning_t tuning;
    const platform_err_t result = chassis_get_tuning(&tuning);
    if (result != PLATFORM_ERR_OK) {
        reply_result(id, result);
        return;
    }
    const long values[] = {
#define CHASSIS_TUNING_FIELD(name, initial, min, max) wire_value(tuning.name),
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
    };
    reply_parameters(id, "TUNE", values, extended ? HOST_TUNING_COUNT : HOST_LEGACY_TUNING_COUNT);
}

static void reply_limits(long id, bool extended)
{
    const long values[] = {
#define CHASSIS_TUNING_FIELD(name, initial, min, max) wire_value(min), wire_value(max),
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
    };
    reply_parameters(id, "LIMITS", values, 2U * (extended ? HOST_TUNING_COUNT : HOST_LEGACY_TUNING_COUNT));
}

/** @brief 解析最多九位的有符号十进制字段 */
static bool read_integer(char **input, long *out)
{
    char *cursor = *input;
    const bool negative = *cursor == '-';
    cursor += negative;
    const char *const first = cursor;
    long value = 0L;
    while (*cursor >= '0' && *cursor <= '9' && cursor - first < 9) {
        value = value * 10L + *cursor++ - '0';
    }
    if (cursor == first || (*cursor != ' ' && *cursor != '\0')) {
        return false;
    }
    *out = negative ? -value : value;
    *input = *cursor == ' ' ? cursor + 1 : cursor;
    return true;
}

static platform_err_t update_tuning(char *input, bool *extended)
{
    long values[HOST_TUNING_COUNT];
    size_t count = 0U;
    for (; *input != '\0' && count < HOST_TUNING_COUNT; ++count) {
        if (!read_integer(&input, &values[count])) {
            return PLATFORM_ERR_PARAM;
        }
    }
    if (*input != '\0' || (count != HOST_LEGACY_TUNING_COUNT && count != HOST_TUNING_COUNT)) {
        return PLATFORM_ERR_PARAM;
    }

    *extended = count == HOST_TUNING_COUNT;
    chassis_tuning_t tuning = {0};
    if (!*extended) {
        const platform_err_t err = chassis_get_tuning(&tuning);
        if (err != PLATFORM_ERR_OK) {
            return err;
        }
    }
    size_t index = 0U;
#define CHASSIS_TUNING_FIELD(name, initial, min, max) \
    if (index < count) { tuning.name = (float)values[index] / 1000.0f; } \
    ++index;
#include "chassis_tuning_fields.def"
#undef CHASSIS_TUNING_FIELD
    return chassis_set_tuning(&tuning);
}

static bool coordinate_ok(long value)
{
    return value >= -HOST_COORD_LIMIT && value <= HOST_COORD_LIMIT;
}

static platform_err_t motion_request(const char *verb, char *input)
{
    long a, b, c;
    if (strcmp(verb, "TURN") == 0) {
        if (read_integer(&input, &a) && *input == '\0' && (a == -1L || a == 1L)) {
            return chassis_turn_90((chassis_turn_t)a);
        }
        return PLATFORM_ERR_PARAM;
    }
    if (!read_integer(&input, &a) || !read_integer(&input, &b)) {
        return PLATFORM_ERR_PARAM;
    }
    const float x = (float)a / 1000.0f;
    const float y = (float)b / 1000.0f;
    if (strcmp(verb, "JOG") == 0) {
        return *input == '\0' ? chassis_set_velocity(x, y, 0.0f) : PLATFORM_ERR_PARAM;
    }
    if (!coordinate_ok(a) || !coordinate_ok(b)) {
        return PLATFORM_ERR_PARAM;
    }
    if (strcmp(verb, "GOTO") == 0) {
        return *input == '\0' ? chassis_move_to(x, y) : PLATFORM_ERR_PARAM;
    }
    if (!read_integer(&input, &c) || *input != '\0') {
        return PLATFORM_ERR_PARAM;
    }
    if (strcmp(verb, "POSE") == 0 && c >= -180000L && c <= 180000L) {
        return chassis_set_pose(x, y, (float)c / 1000.0f);
    }
    if (strcmp(verb, "GOTOTURN") == 0 && (c == -1L || c == 1L)) {
        return chassis_move_then_turn_90(x, y, (chassis_turn_t)c);
    }
    if (strcmp(verb, "GOTOYAW") == 0 && c >= -HOST_TARGET_YAW_LIMIT && c <= HOST_TARGET_YAW_LIMIT) {
        return chassis_move_to_heading(x, y, (float)c / 1000.0f);
    }
    return PLATFORM_ERR_PARAM;
}

/* Navigation extension uses the same ASCII/CRC framing. */
static bool nav_args(char *input, long *values, unsigned count)
{
    for (unsigned i=0;i<count;i++) if (!read_integer(&input,&values[i])) return false;
    return *input=='\0';
}
static bool nav_scene_id(long value) { return value>0L && value<=999999999L; }
static bool nav_halves(long hi, long lo) { return hi>=0 && hi<=65535 && lo>=0 && lo<=65535; }
static void navigation_request(long id, const char *verb, char *input)
{
    long a[10];
    if (strcmp(verb,"NAVRUNINFO")==0 && *input=='\0') {
        reply(id,"NAVRUNINFO 1");return;
    }
    if (strcmp(verb,"NAVRUN")==0 || strcmp(verb,"NAVRUNSTATE")==0) {
        if (!nav_args(input,a,1) || !nav_scene_id(a[0])) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        if (strcmp(verb,"NAVRUN")==0) {
            const platform_err_t result = aux_motor_is_moving() || m8010_diag_busy() ?
                PLATFORM_ERR_BUSY : nav_service_start_run((uint32_t)a[0], HAL_GetTick());
            if (result==PLATFORM_ERR_OK) host_controls_motion=true;
            reply_result(id,result);
        } else {
            nav_run_status_t run;
            const platform_err_t result=nav_service_get_run((uint32_t)a[0],&run);
            if (result!=PLATFORM_ERR_OK) { reply_result(id,result);return; }
            reply(id,"NAVRUNSTATE %lu %u %u %u %u %u",(unsigned long)run.scene_id,(unsigned)run.state,
                (unsigned)run.error,(unsigned)run.stage,(unsigned)run.total,(unsigned)run.action);
        }
        return;
    }
    if (strcmp(verb,"NAVPOLICY")==0 && *input=='\0') {
        reply(id,"NAVPOLICY %u",NAV_CLEARANCE_POLICY_VERSION);return;
    }
    if (strcmp(verb,"NAVINFO")==0 && *input=='\0') {
        const uint32_t checksum=field_map_checksum();
        reply(id,"NAVINFO %u %lu %lu %u %u %u %u %u",NAV_PROTOCOL_VERSION,(unsigned long)(checksum>>16),(unsigned long)(checksum&65535U),(unsigned)NAV_MAX_OBSTACLES,NAV_MAX_STAGES,NAV_COORD_ODOM,(unsigned)NAV_MAX_ROUTE_EDGES,(unsigned)NAV_MAX_ACTIONS);
        return;
    }
    if (strcmp(verb,"NAVBEGIN")==0) {
        if(aux_motor_is_moving() || m8010_diag_busy()){reply_result(id,PLATFORM_ERR_BUSY);return;}
        if (!nav_args(input,a,10) || !nav_scene_id(a[0]) || !nav_halves(a[1],a[2]) ||
            a[3]<1 || a[3]>2 || a[4]!=NAV_COORD_ODOM || a[5]<0 || a[5]>NAV_MAX_OBSTACLES) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        const nav_scene_header_t h={.scene_id=(uint32_t)a[0],.map_checksum=((uint32_t)a[1]<<16)|(uint32_t)a[2],
            .zone=(uint8_t)a[3],.coordinate_frame=(uint8_t)a[4],.obstacle_count=(uint8_t)a[5],
            .robot={(double)a[6]/1000.0,(double)a[7]/1000.0,(double)a[8]/1000.0,(double)a[9]/1000.0}};
        reply_result(id,nav_service_begin(&h,HAL_GetTick()));return;
    }
    if (strcmp(verb,"NAVOBS")==0) {
        if (!nav_args(input,a,5) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>=NAV_MAX_OBSTACLES) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        const nav_obstacle_t o={(double)a[2]/1000.0,(double)a[3]/1000.0,(double)a[4]/1000.0};
        reply_result(id,nav_service_put_obstacle((uint32_t)a[0],(uint8_t)a[1],&o,HAL_GetTick()));return;
    }
    if (strcmp(verb,"NAVCOMMIT")==0) {
        if (!nav_args(input,a,3) || !nav_scene_id(a[0]) || !nav_halves(a[1],a[2])) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        reply_result(id,nav_service_commit((uint32_t)a[0],((uint32_t)a[1]<<16)|(uint32_t)a[2],HAL_GetTick()));return;
    }
    if (strcmp(verb,"NAVPLAN")==0) {
        if(aux_motor_is_moving() || m8010_diag_busy()){reply_result(id,PLATFORM_ERR_BUSY);return;}
        if (!nav_args(input,a,3) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>1 || a[2]<0 || a[2]>=NAV_NODES) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        reply_result(id,nav_service_request_plan((uint32_t)a[0],(uint8_t)a[1],(uint8_t)a[2],HAL_GetTick()));return;
    }
    if (strcmp(verb,"NAVSTATE")==0 || strcmp(verb,"NAVCANCEL")==0) {
        if (!nav_args(input,a,1) || !nav_scene_id(a[0])) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        nav_service_status_t s;const platform_err_t err=nav_service_get_status((uint32_t)a[0],&s);
        if (err!=PLATFORM_ERR_OK) { reply_result(id,err);return; }
        if (strcmp(verb,"NAVCANCEL")==0) { nav_service_cancel(NAV_E_CANCELLED);reply_result(id,PLATFORM_ERR_OK);return; }
        reply(id,"NAVSTATE %lu %u %u %u %u %u %u",(unsigned long)s.scene_id,(unsigned)s.state,(unsigned)s.error,
            (unsigned)s.total,(unsigned)s.completed,(unsigned)s.failed_mask,(unsigned)s.results_valid);return;
    }
    if (strcmp(verb,"NAVBLOCK")==0) {
        if (!nav_args(input,a,3) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>=(long)NAV_MAX_STAGES || a[2]<0 || a[2]>1) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        int ids[NAV_MAX_ROADS];uint8_t count;
        const platform_err_t err=nav_service_get_blocked((uint32_t)a[0],(uint8_t)a[1],(uint8_t)a[2],ids,&count);
        if (err!=PLATFORM_ERR_OK) { reply_result(id,err);return; }
        long values[NAV_MAX_ROADS+4];values[0]=a[0];values[1]=a[1];values[2]=a[2];values[3]=count;
        for (unsigned i=0;i<count;i++) values[i+4]=ids[i];
        reply_parameters(id,"NAVBLOCK",values,count+4U);return;
    }
    if (strcmp(verb,"NAVACTS")==0) {
        if (!nav_args(input,a,3) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>=(long)NAV_MAX_STAGES || a[2]<0 || a[2]>=(long)NAV_MAX_ACTIONS) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        nav_action_t actions[NAV_ACTION_CHUNK];uint16_t total;uint8_t count;
        const platform_err_t err=nav_service_get_actions((uint32_t)a[0],(uint8_t)a[1],(uint16_t)a[2],actions,&total,&count);
        if (err!=PLATFORM_ERR_OK) { reply_result(id,err);return; }
        long values[5U+4U*NAV_ACTION_CHUNK];values[0]=a[0];values[1]=a[1];values[2]=total;values[3]=a[2];values[4]=count;
        for (unsigned i=0;i<count;i++) {
            values[5U+4U*i]=(long)actions[i].type;values[6U+4U*i]=(long)llround(actions[i].point.x*1000.0);
            values[7U+4U*i]=(long)llround(actions[i].point.y*1000.0);values[8U+4U*i]=(long)llround(actions[i].yaw*1000.0);
        }
        reply_parameters(id,"NAVACTS",values,5U+4U*count);return;
    }
    if (strcmp(verb,"NAVPOINTS")==0) {
        if (!nav_args(input,a,3) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>=(long)NAV_MAX_STAGES || a[2]<0 || a[2]>=(long)NAV_MAX_ROUTE_POINTS) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        nav_point_t points[NAV_POINT_CHUNK];uint16_t total;uint8_t count;
        const platform_err_t err=nav_service_get_points((uint32_t)a[0],(uint8_t)a[1],(uint16_t)a[2],points,&total,&count);
        if (err!=PLATFORM_ERR_OK) { reply_result(id,err);return; }
        long values[5U+2U*NAV_POINT_CHUNK];values[0]=a[0];values[1]=a[1];values[2]=total;values[3]=a[2];values[4]=count;
        for (unsigned i=0;i<count;i++) { values[5U+2U*i]=(long)llround(points[i].x*1000.0);values[6U+2U*i]=(long)llround(points[i].y*1000.0); }
        reply_parameters(id,"NAVPOINTS",values,5U+2U*count);return;
    }
    if (strcmp(verb,"NAVPATH")==0) {
        if (!nav_args(input,a,2) || !nav_scene_id(a[0]) || a[1]<0 || a[1]>=(long)NAV_MAX_STAGES) { reply_result(id,PLATFORM_ERR_PARAM);return; }
        nav_stage_result_t s;const platform_err_t err=nav_service_get_stage((uint32_t)a[0],(uint8_t)a[1],&s);
        if (err!=PLATFORM_ERR_OK) { reply_result(id,err);return; }
        long values[NAV_MAX_ROUTE_EDGES+10];values[0]=a[0];values[1]=a[1];values[2]=s.from;values[3]=s.to;
        values[4]=s.plan.route.ok?1:0;values[5]=(long)llround(s.plan.route.length*1000.0);values[6]=s.plan.route.count;
        values[7]=s.plan.turn_index;values[8]=(long)llround(s.plan.start_yaw*1000.0);values[9]=(long)llround(s.plan.target_yaw*1000.0);
        for (int i=0;i<s.plan.route.count;i++) values[i+10]=s.plan.route.edges[i];
        reply_parameters(id,"NAVPATH",values,(size_t)s.plan.route.count+10U);return;
    }
    reply_result(id,PLATFORM_ERR_NOT_SUPPORTED);
}

static void auxiliary_request(long id,const char *verb,char *input)
{
    long a[5];
    if(strcmp(verb,"AXINFO")==0 && *input=='\0'){
        reply(id,"AXINFO 1 %u %u %u %u %ld %u %u",CFG_ZDT_SLOT4_ADDR,CFG_ZDT_SLOT5_ADDR,ZDT_RPM_X10_MAX,ZDT_ACCEL_MAX,AUX_PULSE_LIMIT,AUX_FEEDBACK_MS,AUX_SPEED_LEASE_MS);return;
    }
    if(strcmp(verb,"AXGET")==0){
        if(!nav_args(input,a,1)||a[0]<1||a[0]>255){reply_result(id,PLATFORM_ERR_PARAM);return;}
        aux_status_t s;const platform_err_t error=aux_motor_get((uint8_t)a[0],&s);if(error!=PLATFORM_ERR_OK){reply_result(id,error);return;}
        const uint64_t bits=(uint64_t)s.feedback.position_raw;const uint32_t now=HAL_GetTick();
        reply(id,"AXSTATE %u %lu %u %d %u %u %u %lu %lu %lu %lu %u %u %u %u %u",(unsigned)s.address,(unsigned long)s.sequence,(unsigned)s.phase,(int)s.error,(unsigned)s.op,
            (unsigned)s.feedback.position_valid,(unsigned)s.feedback.flags_valid,(unsigned long)(bits>>32),(unsigned long)(bits&UINT32_MAX),
            (unsigned long)(s.feedback.position_valid?now-s.feedback.position_ms:UINT32_MAX),(unsigned long)(s.feedback.flags_valid?now-s.feedback.flags_ms:UINT32_MAX),
            (unsigned)s.feedback.flags,(unsigned)s.feedback.faults,(unsigned)s.feedback.latched_flags,(unsigned)s.feedback.latched_faults,(unsigned)s.enable_confirmed);return;
    }
    if(strcmp(verb,"AXREAD")==0){if(!nav_args(input,a,1)||a[0]<1||a[0]>255){reply_result(id,PLATFORM_ERR_PARAM);return;}reply_result(id,aux_motor_refresh((uint8_t)a[0]));return;}
    aux_request_t r={0};
    if(strcmp(verb,"AXEN")==0){
        if(!nav_args(input,a,2)||(a[1]!=0&&a[1]!=1)){reply_result(id,PLATFORM_ERR_PARAM);return;}r.op=a[1]?AUX_ENABLE:AUX_DISABLE;
    }else if(strcmp(verb,"AXSTOP")==0){if(!nav_args(input,a,1)){reply_result(id,PLATFORM_ERR_PARAM);return;}r.op=AUX_STOP;
    }else if(strcmp(verb,"AXSPD")==0){
        if(!nav_args(input,a,3)||a[1]<-(long)ZDT_RPM_X10_MAX||a[1]>(long)ZDT_RPM_X10_MAX||a[2]<0||a[2]>(long)ZDT_ACCEL_MAX){reply_result(id,PLATFORM_ERR_PARAM);return;}
        r=(aux_request_t){.op=AUX_SPEED,.value=(int32_t)a[1],.accel=(uint8_t)a[2]};
    }else if(strcmp(verb,"AXPOS")==0){
        if(!nav_args(input,a,5)||a[1]<0||a[1]>ZDT_POS_REL_NOW||a[2]<-AUX_PULSE_LIMIT||a[2]>AUX_PULSE_LIMIT||a[3]<1||a[3]>(long)ZDT_RPM_X10_MAX||a[4]<0||a[4]>(long)ZDT_ACCEL_MAX){reply_result(id,PLATFORM_ERR_PARAM);return;}
        r=(aux_request_t){.op=AUX_POSITION,.mode=(uint8_t)a[1],.value=(int32_t)a[2],.speed=(uint16_t)a[3],.accel=(uint8_t)a[4]};
    }else{reply_result(id,PLATFORM_ERR_NOT_SUPPORTED);return;}
    if(a[0]<1||a[0]>255){reply_result(id,PLATFORM_ERR_PARAM);return;}
    if(r.op!=AUX_STOP&&r.op!=AUX_DISABLE&&(nav_service_is_busy() || m8010_diag_busy())){reply_result(id,PLATFORM_ERR_BUSY);return;}
    uint32_t sequence;const platform_err_t error=aux_motor_submit((uint8_t)a[0],r,HAL_GetTick(),&sequence);
    if(error!=PLATFORM_ERR_OK){reply_result(id,error);return;}
    reply(id,"AXACK %ld %lu",a[0],(unsigned long)sequence);
}

static void rotation_request(long id, const char *verb, char *input)
{
    const long max_gain = wire_value(BSP_M8010_MAX_GAIN);
    long args[4];
    if (strcmp(verb, "RINFO") == 0 && *input == '\0') {
        reply(id, "RINFO 1 %ld", max_gain);
        return;
    }
    if (strcmp(verb, "RGET") == 0 && *input == '\0') {
        m8010_diag_state_t s;
        m8010_diag_get(&s);
        const bsp_m8010_feedback_t *f = &s.feedback;
        reply(id, "RSTATE %u %d %u %d %u %u %u %ld %ld %ld %lu %u %u %ld",
              (unsigned)s.phase, (int)s.error, (unsigned)s.id, (int)s.direction,
              (unsigned)s.kp_x1000, (unsigned)s.kd_x1000, (unsigned)s.feedback_valid,
              (long)f->encoder_counts, wire_value(f->angle_deg), wire_value(f->speed_deg_s),
              (unsigned long)(s.feedback_valid ? f->age_ms : UINT32_MAX),
              (unsigned)f->mode, (unsigned)f->motor_error, wire_value(s.target_deg));
        return;
    }
    if (strcmp(verb, "RSTOP") == 0 && *input == '\0') {
        m8010_diag_stop();
        reply_result(id, PLATFORM_ERR_OK);
        return;
    }
    if (strcmp(verb, "RINIT") == 0) {
        if (!nav_args(input, args, 2U) || args[0] < 0L || args[0] > 14L ||
            (args[1] != 1L && args[1] != -1L)) {
            reply_result(id, PLATFORM_ERR_PARAM);
            return;
        }
        reply_result(id, m8010_diag_open((uint8_t)args[0], (int8_t)args[1]));
        return;
    }
    if (strcmp(verb, "RGAIN") == 0) {
        if (!nav_args(input, args, 2U) || args[0] < 1L || args[0] > max_gain ||
            args[1] < 0L || args[1] > max_gain) {
            reply_result(id, PLATFORM_ERR_PARAM);
            return;
        }
        reply_result(id, m8010_diag_gains((uint16_t)args[0], (uint16_t)args[1]));
        return;
    }
    if (strcmp(verb, "RMOVE") == 0) {
        if (!nav_args(input, args, 4U)) {
            reply_result(id, PLATFORM_ERR_PARAM);
            return;
        }
        chassis_status_t chassis;
        const platform_err_t read = chassis_get_status(&chassis);
        if (read != PLATFORM_ERR_OK) {
            reply_result(id, read);
        } else if (chassis.phase != CHASSIS_MOTION_IDLE || chassis.shutdown_pending ||
                   nav_service_is_busy() || aux_motor_is_moving()) {
            reply_result(id, PLATFORM_ERR_BUSY);
        } else {
            reply_result(id, m8010_diag_move(args[0] / 1000.0f, args[1] / 1000.0f,
                                            args[2] / 1000.0f, args[3] / 1000.0f));
        }
        return;
    }
    reply_result(id, PLATFORM_ERR_NOT_SUPPORTED);
}

/** @brief 分发完整且校验通过的命令 */
static void dispatch(char *body)
{
    long id;
    check_heartbeat();
    if (host_uart_faulted() || !read_integer(&body, &id) || id < 0L || *body == '\0') {
        return;
    }
    char *input = strchr(body, ' ');
    if (input != NULL) {
        *input++ = '\0';
    } else {
        input = body + strlen(body);
    }
    if (id == 0L && strcmp(body, "PING") == 0 && *input == '\0') {
        if (greeted) {
            heartbeat_ms = HAL_GetTick();
            heartbeat_seen = true;
            reply_state(id);
        }
        return;
    }
    if (id == 0L && strcmp(body, "DIAG") == 0 && *input == '\0') {
        if (greeted && heartbeat_seen) {
            reply_diagnostics();
        }
        return;
    }
    if (id == 0L && strcmp(body, "JOG") != 0) {
        return;
    }
    if (strcmp(body, "STOP") == 0 && *input == '\0') {
        nav_service_cancel(NAV_E_CANCELLED);
        aux_motor_stop_all();
        m8010_diag_stop();
        reply_result(id, chassis_stop());
    } else if (strcmp(body, "DISARM") == 0 && *input == '\0') {
        nav_service_cancel(NAV_E_CANCELLED);
        aux_motor_stop_all();
        m8010_diag_stop();
        const platform_err_t result = chassis_disarm();
        if (result == PLATFORM_ERR_OK) {
            host_controls_motion = false;
        }
        reply_result(id, result);
    } else if (strcmp(body, "HELLO") == 0 && *input == '\0') {
        drop_session();
        greeted = true;
        reply(id, "HELLO 1 %u %ld", BOARD_HOST_WATCHDOG_MS, HOST_COORD_LIMIT);
    } else if (!greeted || !heartbeat_seen) {
        reply_result(id, PLATFORM_ERR_NOT_INITIALIZED);
    } else if (strcmp(body, "FAULTGET") == 0) {
        long a[2];
        if (!nav_args(input, a, 2) || a[0] < 1 || a[1] < 0 || a[1] > (long)CHASSIS_WHEEL_COUNT) {
            reply_result(id, PLATFORM_ERR_PARAM);
        } else reply_fault_page(id, (uint32_t)a[0], (unsigned)a[1]);
    } else if (strncmp(body, "AX", 2U) == 0) {
        auxiliary_request(id,body,input);
    } else if (*body == 'R') {
        rotation_request(id, body, input);
    } else if (strncmp(body, "NAV", 3U) == 0) {
        navigation_request(id, body, input);
    } else if (strcmp(body, "TUNE") == 0 && (*input == '\0' || strcmp(input, "TURN") == 0)) {
        reply_tuning(id, *input != '\0');
    } else if (strcmp(body, "LIMITS") == 0 && (*input == '\0' || strcmp(input, "TURN") == 0)) {
        reply_limits(id, *input != '\0');
    } else if (strcmp(body, "SET") == 0) {
        bool extended;
        const platform_err_t result = nav_service_is_busy() ? PLATFORM_ERR_BUSY : update_tuning(input, &extended);
        if (result == PLATFORM_ERR_OK) {
            reply_tuning(id, extended);
        } else {
            reply_result(id, result);
        }
    } else if (strcmp(body, "ARM") == 0 && *input == '\0') {
        const platform_err_t result = nav_service_is_busy() ? PLATFORM_ERR_BUSY : chassis_arm();
        if (result == PLATFORM_ERR_OK) {
            host_controls_motion = true;
        }
        reply_result(id, result);
    } else if (strcmp(body, "POSE") == 0) {
        reply_result(id, nav_service_is_busy() ? PLATFORM_ERR_BUSY : motion_request(body, input));
    } else if (strcmp(body, "JOG") == 0 || strcmp(body, "GOTO") == 0 ||
               strcmp(body, "TURN") == 0 || strcmp(body, "GOTOTURN") == 0 || strcmp(body, "GOTOYAW") == 0) {
        const platform_err_t result = nav_service_is_busy() || m8010_diag_busy() ?
            PLATFORM_ERR_BUSY : motion_request(body, input);
        if (result == PLATFORM_ERR_OK) {
            host_controls_motion = true;
        }
        reply_result(id, result);
    } else {
        reply_result(id, PLATFORM_ERR_NOT_SUPPORTED);
    }
}

static void process_frame(void)
{
    incoming[incoming_size] = '\0';
    char *const marker = strchr(incoming, '*');
    if (marker == NULL || strlen(marker + 1) != 4U) {
        return;
    }
    uint16_t received_crc = 0U;
    for (const char *p = marker + 1; *p != '\0'; ++p) {
        unsigned digit;
        if (*p >= '0' && *p <= '9') {
            digit = (unsigned)(*p - '0');
        } else if (*p >= 'A' && *p <= 'F') {
            digit = (unsigned)(*p - 'A' + 10);
        } else {
            return;
        }
        received_crc = (uint16_t)((received_crc << 4U) | digit);
    }
    *marker = '\0';
    if (crc16(incoming) == received_crc) {
        dispatch(incoming);
    }
}

static void receive_byte(uint8_t byte)
{
    if (byte == '@') {
        incoming_size = 0U;
        collecting = true;
    } else if (collecting && byte == '\n') {
        collecting = false;
        process_frame();
    } else if (collecting && byte >= ' ' && byte <= '~' && incoming_size < sizeof incoming - 1U) {
        incoming[incoming_size++] = (char)byte;
    } else {
        collecting = false;
    }
}

void chassis_host_task(void *argument)
{
    (void)argument;
    const uint32_t period = (osKernelGetTickFreq() * BOARD_HOST_PERIOD_MS + 999U) / 1000U;
    for (;;) {
        check_heartbeat();
        if (host_uart_faulted()) {
            drop_session();
            collecting = false;
            (void)host_uart_restart();
        }
        uint8_t byte;
        for (unsigned count = 0U; count < HOST_RX_BUDGET && host_uart_read(&byte); ++count) {
            receive_byte(byte);
        }
        m8010_diag_step();
        (void)osDelay(period);
    }
}
