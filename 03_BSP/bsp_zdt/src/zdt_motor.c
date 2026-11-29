/**
 * @file    zdt_motor.c
 * @brief   ZDT_X42S 单电机对象 / 多电机总线对象实现（纯逻辑、平台无关）
 *
 */

#include "zdt_motor.h"

#include <stddef.h>

/**
 * @brief 根据“安装基础方向 + 速度正负号”得到真正发送给 ZDT 的方向
 * @param base     底盘逻辑正方向对应的协议方向
 * @param negative true=本次目标速度为负，需要把基础方向反转
 */
static zdt_dir_t pick_dir(zdt_dir_t base, bool negative)
{
    // 0.正速度直接使用安装基础方向
    if (!negative) {
        return base;
    }
    // 1.负速度把 CW/CCW 对调
    return (base == ZDT_DIR_CW) ? ZDT_DIR_CCW : ZDT_DIR_CW;
}

/**
 * @brief 安全取得 int16_t 速度命令绝对值
 * @note  先提升到 int32_t 再取反，避免对 int16_t 最小值直接取负时溢出。
 */
static uint16_t speed_x10_abs(int16_t speed_x10)
{
    int32_t val = (int32_t)speed_x10;

    // 0.先在 32 位范围内完成符号处理
    if (val < 0) {
        val = -val;
    }
    // 1.FW_Emm + S_Vel_IS=Enable 时当前协议原始上限为 3000，安全落入 uint16_t
    return (uint16_t)val;
}

/**
 * @brief 速度模式公共实现
 * @param motor     电机对象
 * @param speed_x10 有符号速度，1 LSB=0.1 RPM
 * @param accel     加速度档位
 * @param buffered  false=sync0立即执行；true=sync1缓存等待同步触发
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
static zdt_status_t motor_run_speed_common(zdt_motor_t *motor,
                                           int16_t speed_x10,
                                           uint8_t accel,
                                           bool buffered)
{
    uint8_t frame[ZDT_FRAME_MAX]; /* 协议层输出临时帧 */
    uint16_t flen = 0U;           /* 实际帧长度 */
    zdt_speed_t spd;              /* 无符号协议速度参数 */
    zdt_status_t ret;

    /* 先校验，不提前修改上次成功发送的目标缓存。 */
    if (motor == NULL) return ZDT_ERR_PARAM;
    if (motor->is_inited == 0U || motor->pf_send == NULL) return ZDT_ERR_INIT;
    if (speed_x10 > (int16_t)ZDT_RPM_X10_MAX ||
        speed_x10 < -(int16_t)ZDT_RPM_X10_MAX) return ZDT_ERR_PARAM;

    // 1.把“有符号底盘轮速”转换为 ZDT 的“方向 + 绝对速度”
    spd.dir     = pick_dir(motor->dir, speed_x10 < 0);
    spd.rpm_x10 = speed_x10_abs(speed_x10);
    spd.accel   = accel;

    // 2.根据 buffered 选择立即执行帧或同步缓存帧
    if (buffered) {
        ret = zdt_cmd_speed_buffered(frame, (uint16_t)sizeof(frame),
                                     motor->addr, &spd, &flen);
    } else {
        ret = zdt_cmd_speed(frame, (uint16_t)sizeof(frame),
                            motor->addr, &spd, &flen);
    }
    if (ret != ZDT_OK) {
        return ret;
    }

    /* 完成发送才提交目标缓存；buffered 只代表电机已收到待触发命令。 */
    ret = motor->pf_send(motor, frame, flen);
    if (ret == ZDT_OK) {
        motor->speed_x10 = speed_x10;
        motor->accel = accel;
    }
    return ret;
}

/**
 * @brief  初始化一个 ZDT 单电机对象
 * @param  motor       电机对象
 * @param  addr        ZDT 地址，必须为 1~255
 * @param  dir         安装方向补偿：底盘逻辑正转对应的协议方向
 * @param  pf_send     单机物理帧发送接口
 * @retval ZDT_OK / ZDT_ERR_PARAM
 */
zdt_status_t zdt_motor_inst(zdt_motor_t *motor, uint8_t addr, zdt_dir_t dir,
                            zdt_send_fn_t pf_send)
{
    // 0.校验对象指针与平台能力
    if ((motor == NULL) || (pf_send == NULL)) {
        return ZDT_ERR_PARAM;
    }
    // 1.单机地址不能是广播地址，安装方向只能取 CW/CCW
    if ((addr == ZDT_ADDR_BROADCAST) ||
        ((uint8_t)dir > (uint8_t)ZDT_DIR_CCW)) {
        return ZDT_ERR_PARAM;
    }

    // 2.初始化软件状态与电机身份
    motor->is_inited    = 1U;
    motor->is_enabled   = 0U;
    motor->addr         = addr;
    motor->dir          = dir;
    motor->speed_x10    = 0;
    motor->accel        = 0U;
    motor->position_raw = 0;
    motor->encoder_raw  = 0U;

    // 3.保存逻辑帧发送接口
    motor->pf_send      = pf_send;
    return ZDT_OK;
}

/**
 * @brief  构建并发送单机使能命令（0xF3）
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / 发送接口错误
 * @note   返回 ZDT_OK 只表示物理帧已成功提交，不等价于已经收到驱动器 ACK。
 */
zdt_status_t zdt_motor_enable(zdt_motor_t *motor)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    // 0.校验对象状态
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    // 1.由协议层构建 F3 使能帧
    ret = zdt_cmd_enable(frame, (uint16_t)sizeof(frame),
                         motor->addr, true, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }

    // 2.提交物理发送；成功仅表示发送接口接受该帧，不代表已经收到 F3 ACK
    ret = motor->pf_send(motor, frame, flen);
    if (ret == ZDT_OK) {
        motor->is_enabled = 1U;
    }
    return ret;
}

/**
 * @brief  构建并发送单机失能命令（0xF3）
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / 发送接口错误
 * @note   motor->is_enabled 是软件提交状态，不是驱动器 ACK 确认状态。
 */
zdt_status_t zdt_motor_disable(zdt_motor_t *motor)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    // 0.校验对象状态
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    // 1.由协议层构建 F3 失能帧
    ret = zdt_cmd_enable(frame, (uint16_t)sizeof(frame),
                         motor->addr, false, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }

    // 2.提交物理发送并更新软件状态
    ret = motor->pf_send(motor, frame, flen);
    if (ret == ZDT_OK) {
        motor->is_enabled = 0U;
    }
    return ret;
}

/**
 * @brief  仅校验并保存目标速度，不发送任何协议帧
 * @param  motor     电机对象
 * @param  speed_x10 有符号目标速度，1 LSB=0.1 RPM
 * @param  accel     加速度档位
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT
 * @note   Handler 会在四轮同步发送前先用本函数预检查整组参数，避免半批次缓存。
 */
zdt_status_t zdt_motor_set_speed(zdt_motor_t *motor, int16_t speed_x10,
                                 uint8_t accel)
{
    // 0.校验对象
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }
    // 1.FW_Emm 原始 F6 字段范围为 0..3000；S_Vel_IS=Enable 后即 ±300.0 RPM
    if ((speed_x10 > (int16_t)ZDT_RPM_X10_MAX) ||
        (speed_x10 < -(int16_t)ZDT_RPM_X10_MAX)) {
        return ZDT_ERR_PARAM;
    }

    // 2.仅更新对象缓存；真正发送由 run_speed / Handler 完成
    motor->speed_x10 = speed_x10;
    motor->accel = accel;
    return ZDT_OK;
}

/**
 * @brief  单机立即速度控制（0xF6，sync=0）
 * @param  motor     电机对象
 * @param  speed_x10 有符号目标速度，1 LSB=0.1 RPM
 * @param  accel     加速度档位
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_run_speed(zdt_motor_t *motor, int16_t speed_x10,
                                 uint8_t accel)
{
    return motor_run_speed_common(motor, speed_x10, accel, false);
}

/**
 * @brief  单机同步缓存速度控制（0xF6，sync=1）
 * @param  motor     电机对象
 * @param  speed_x10 有符号目标速度，1 LSB=0.1 RPM
 * @param  accel     加速度档位
 * @retval ZDT_OK / ZDT_ERR_xxx
 * @note   本函数只写入该电机的同步缓存，整组电机全部缓存成功后还必须调用 zdt_group_sync()。
 */
zdt_status_t zdt_motor_run_speed_buffered(zdt_motor_t *motor,
                                          int16_t speed_x10,
                                          uint8_t accel)
{
    return motor_run_speed_common(motor, speed_x10, accel, true);
}

/**
 * @brief  单机位置模式控制（0xFD）
 * @param  motor   电机对象
 * @param  mode    位置模式
 * @param  pulse   有符号目标位置量；正负号用于推导协议方向
 * @param  rpm_x10 位置运动速度，1 LSB=0.1 RPM
 * @param  accel   加速度档位
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_run_pos(zdt_motor_t *motor, zdt_pos_mode_t mode,
                               int32_t pulse, uint16_t rpm_x10, uint8_t accel)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_pos_t pos;
    zdt_status_t ret;

    // 0.校验对象及位置模式速度范围
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }
    if (rpm_x10 > ZDT_RPM_X10_MAX) {
        return ZDT_ERR_PARAM;
    }

    // 1.位置正负号决定本次协议方向；速度字段仍使用 0.1 RPM 单位
    pos.dir     = pick_dir(motor->dir, pulse < 0);
    pos.rpm_x10 = rpm_x10;
    pos.accel   = accel;
    pos.pulse   = (pulse >= 0) ? (uint32_t)pulse
                               : (uint32_t)(-(int64_t)pulse);
    pos.mode    = mode;

    // 2.构建 FD 帧并发送
    ret = zdt_cmd_pos(frame, (uint16_t)sizeof(frame), motor->addr,
                      &pos, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }
    return motor->pf_send(motor, frame, flen);
}

/**
 * @brief  触发单机回零（0x9A）
 * @param  motor 电机对象
 * @param  mode  回零模式
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_home(zdt_motor_t *motor, zdt_home_mode_t mode)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    // 0.校验对象状态
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    // 1.构建 9A 回零帧并发送
    ret = zdt_cmd_home(frame, (uint16_t)sizeof(frame), motor->addr,
                       mode, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }
    return motor->pf_send(motor, frame, flen);
}

/**
 * @brief  主动读取当前电机实时位置（0x36）
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_read_pos(zdt_motor_t *motor)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    // 0.校验对象状态
    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    // 1.构建 addr 36 6B
    ret = zdt_cmd_read_pos(frame, (uint16_t)sizeof(frame),
                           motor->addr, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }
    // 2.提交发送，位置返回由共享 RX -> Handler 异步解析
    return motor->pf_send(motor, frame, flen);
}

/**
 * @brief  主动读取当前电机经过线性化校准的编码器值（0x31）
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_request_encoder(zdt_motor_t *motor)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    ret = zdt_cmd_read_encoder(frame, (uint16_t)sizeof(frame),
                               motor->addr, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }
    return motor->pf_send(motor, frame, flen);
}

/**
 * @brief  主动读取当前电机状态标志（0x3A）
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_xxx
 */
zdt_status_t zdt_motor_request_flags(zdt_motor_t *motor)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    if (motor == NULL) {
        return ZDT_ERR_PARAM;
    }
    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    ret = zdt_cmd_read_flags(frame, (uint16_t)sizeof(frame),
                             motor->addr, &flen);
    if (ret != ZDT_OK) {
        return ret;
    }
    return motor->pf_send(motor, frame, flen);
}

/**
 * @brief  在一段原始 RX 数据中寻找并解析属于当前电机的合法返回帧
 * @param  motor 电机对象
 * @param  data  原始共享串口数据
 * @param  len   数据长度
 * @param  out   解析结果
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / ZDT_ERR
 * @note   解析到 0x36 后会同时更新 motor->pos_pulse，并按安装方向统一反馈正负号。
 *         解析到 0x31 后会保存原始物理计数值 encoder_raw（不做方向符号变换）。
 */
zdt_status_t zdt_motor_parse(zdt_motor_t *motor,
                             const uint8_t *data,
                             uint16_t len,
                             zdt_rx_t *out)
{
    zdt_status_t ret;

    // 0.检查输入
    if ((motor == NULL) || (data == NULL) || (out == NULL)) {
        return ZDT_ERR_PARAM;
    }

    if (motor->is_inited == 0U) {
        return ZDT_ERR_INIT;
    }

    //  1.解析这一整帧
    ret = zdt_decode(data, len, out);
    if (ret != ZDT_OK) {
        return ret;
    }

    // 2.检查该返回是不是属于当前 motor
    if (out->addr != motor->addr) {
        return ZDT_ERR;
    }

    // 3.实时位置返回。
    if (out->kind == ZDT_RX_POS) {

        if (motor->dir == ZDT_DIR_CCW) {
            out->position_raw = -out->position_raw;
        }

        motor->position_raw = out->position_raw;
    } else if (out->kind == ZDT_RX_ENCODER) {
        /* encoder_raw 为单圈原始物理读数，不做符号/方向变换 */
        motor->encoder_raw = out->encoder_raw;
    }

    return ZDT_OK;
}

/**
 * @brief  初始化一条 ZDT 多机总线对象
 * @param  group   总线对象
 * @param  pf_send 总线级发送接口，用于 00 AA 多电机帧和广播同步触发
 * @retval ZDT_OK / ZDT_ERR_PARAM
 */
zdt_status_t zdt_group_inst(zdt_group_t *group,
                            zdt_grp_send_fn_t pf_send)
{
    uint8_t i;

    // 0.校验对象和广播发送能力
    if ((group == NULL) || (pf_send == NULL)) {
        return ZDT_ERR_PARAM;
    }

    // 1.清空槽位并保存发送接口
    group->is_inited = 1U;
    group->count = 0U;
    group->pf_send = pf_send;
    for (i = 0U; i < ZDT_GROUP_MAX; ++i) {
        group->motors[i] = NULL;
    }
    return ZDT_OK;
}

/**
 * @brief  把一个电机对象绑定到指定总线槽位
 * @param  group 总线对象
 * @param  slot  逻辑槽位；当前底盘 0/1/2/3=LB/LF/RF/RB
 * @param  motor 电机对象
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / ZDT_ERR_RES
 */
zdt_status_t zdt_group_bind(zdt_group_t *group, uint16_t slot,
                            zdt_motor_t *motor)
{
    // 0.校验总线、电机及槽位
    if ((group == NULL) || (motor == NULL) || (slot >= ZDT_GROUP_MAX)) {
        return ZDT_ERR_PARAM;
    }
    if ((group->is_inited == 0U) || (motor->is_inited == 0U)) {
        return ZDT_ERR_INIT;
    }
    if (group->motors[slot] != NULL) {
        return ZDT_ERR_RES;
    }

    // 1.建立槽位到电机对象的映射，并更新有效电机数
    group->motors[slot] = motor;
    group->count++;
    return ZDT_OK;
}

/**
 * @brief  使用 X42S 0xAA 多电机命令一次下发整组速度
 * @param  group     总线对象
 * @param  speed_x10 按槽位排列的有符号速度数组，1 LSB=0.1 RPM
 * @param  n         电机数量，要求 n==group->count 且 0..n-1 槽位连续有效
 * @param  accel     本组共用 FW_Emm 加速度档位
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / ZDT_ERR_RES / 发送接口错误
 *
 * @note
 *  本函数只产生一次 group->pf_send()：
 *      00 AA LenH LenL + N 条完整 F6 子命令 + 6B
 *
 *  传统“逐台 sync=1 + FF66”仍由
 *      zdt_motor_run_speed_buffered() + zdt_group_sync()
 *  提供，但当前 X42S 四轮周期速度更新不再走那条低吞吐路径。
 */
zdt_status_t zdt_group_run_speed_x10(zdt_group_t *group,
                                     const int16_t *speed_x10,
                                     uint8_t n,
                                     uint8_t accel)
{
    uint8_t frame[ZDT_MULTI_FRAME_MAX];
    zdt_multi_t mb;
    zdt_speed_t spd;
    zdt_motor_t *motor;
    uint16_t flen = 0U;
    uint8_t i;
    zdt_status_t ret;

    // 0.先校验总线、数量和发送能力
    if ((group == NULL) || (speed_x10 == NULL)) {
        return ZDT_ERR_PARAM;
    }
    if ((group->is_inited == 0U) || (group->pf_send == NULL)) {
        return ZDT_ERR_INIT;
    }
    if ((n == 0U) || (n > ZDT_GROUP_MAX) || (n != group->count)) {
        return ZDT_ERR_PARAM;
    }

    /*
     * 1.第一遍只做整组合法性检查。
     * 不先修改任何 motor 缓存，避免中途发现空槽/非法速度时留下半组新状态。
     */
    for (i = 0U; i < n; ++i) {
        motor = group->motors[i];
        if ((motor == NULL) || (motor->is_inited == 0U)) {
            return ZDT_ERR_INIT;
        }
        if ((speed_x10[i] > (int16_t)ZDT_RPM_X10_MAX) ||
            (speed_x10[i] < -(int16_t)ZDT_RPM_X10_MAX)) {
            return ZDT_ERR_PARAM;
        }
    }

    // 2.初始化 X42S 00 AA 外层帧
    ret = zdt_multi_init(&mb, frame, (uint16_t)sizeof(frame));
    if (ret != ZDT_OK) {
        return ret;
    }

    // 3.逐槽位生成安装方向补偿后的 F6 子命令，并写入同一条 00 AA 帧
    for (i = 0U; i < n; ++i) {
        motor = group->motors[i];

        spd.dir = pick_dir(motor->dir, speed_x10[i] < 0);
        spd.rpm_x10 = speed_x10_abs(speed_x10[i]);
        spd.accel = accel;

        ret = zdt_multi_add_speed(&mb, motor->addr, &spd);
        if (ret != ZDT_OK) {
            return ret;
        }
    }

    /* 完整逻辑命令发送成功后才提交软件目标；TXOK 不是电机到速确认。 */
    ret = zdt_multi_done(&mb, &flen);
    if (ret != ZDT_OK) return ret;
    ret = group->pf_send(frame, flen);
    if (ret != ZDT_OK) return ret;
    for (i = 0U; i < n; ++i) {
        group->motors[i]->speed_x10 = speed_x10[i];
        group->motors[i]->accel = accel;
    }
    return ZDT_OK;
}

/**
 * @brief  发送传统多机同步触发命令：00 FF 66 6B
 * @param  group 总线对象
 * @retval ZDT_OK / ZDT_ERR_PARAM / ZDT_ERR_INIT / 发送接口错误
 * @note   调用前应确保目标电机已经分别收到 sync=1 的缓存命令。
 */
zdt_status_t zdt_group_sync(zdt_group_t *group)
{
    uint8_t frame[ZDT_FRAME_MAX];
    uint16_t flen = 0U;
    zdt_status_t ret;

    // 0.校验总线对象
    if (group == NULL) {
        return ZDT_ERR_PARAM;
    }
    if ((group->is_inited == 0U) || (group->pf_send == NULL)) {
        return ZDT_ERR_INIT;
    }

    // 1.由协议层构建广播同步帧
    ret = zdt_cmd_sync_all(frame, (uint16_t)sizeof(frame), &flen);
    if (ret != ZDT_OK) {
        return ret;
    }

    // 2.通过总线级发送接口提交 00 FF 66 6B
    return group->pf_send(frame, flen);
}

zdt_status_t zdt_motor_stop_now(zdt_motor_t *motor)
{
    uint8_t frame[5];
    uint16_t size;
    zdt_status_t status;
    if (motor == NULL) return ZDT_ERR_PARAM;
    if (!motor->is_inited || motor->pf_send == NULL) return ZDT_ERR_INIT;
    status = zdt_cmd_stop(frame, sizeof(frame), motor->addr, &size);
    if (status != ZDT_OK) return status;
    status = motor->pf_send(motor, frame, size);
    if (status == ZDT_OK) motor->speed_x10 = 0;
    return status;
}
