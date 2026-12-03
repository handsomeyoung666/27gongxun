/**
 * @file
 * @brief ZDT 多电机 CAN 板级配置
 * @note 槽位依次为左后 左前 右前 右后 机械臂 X 轴和 Z 轴
 */

#ifndef BOARD_ZDT_CONFIG_H
#define BOARD_ZDT_CONFIG_H

#include "can_port.h"
#include "zdt_cmd.h"

/** @brief ZDT 电机总线使用的逻辑 CAN 通道 */
#define CFG_ZDT_CAN                    EN_CORE_CAN_ZDT

/** @brief 每个 ZDT CAN 分包等待发送完成的最大时间 单位毫秒 */
#define CFG_ZDT_CAN_TX_TIMEOUT_MS      20U

/** @brief ZDT 逻辑槽位总数 须与适配层槽位表一致 */
#define CFG_ZDT_MOTOR_COUNT            6U

/** @brief 底盘同步组槽位数 从槽位零开始按固定轮序绑定 */
#define CFG_ZDT_CHASSIS_MOTOR_COUNT    4U

/** @brief 左后轮是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT0_PRESENT          1U

/** @brief 左后轮 ZDT 设备地址 总线内须唯一 */
#define CFG_ZDT_SLOT0_ADDR             0x01U

/** @brief 左后轮的逻辑正转对应的电机协议方向 */
#define CFG_ZDT_SLOT0_DIR              ZDT_DIR_CW

/** @brief 左前轮是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT1_PRESENT          1U

/** @brief 左前轮 ZDT 设备地址 总线内须唯一 */
#define CFG_ZDT_SLOT1_ADDR             0x02U

/** @brief 左前轮的逻辑正转对应的电机协议方向 */
#define CFG_ZDT_SLOT1_DIR              ZDT_DIR_CW

/** @brief 右前轮是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT2_PRESENT          1U

/** @brief 右前轮 ZDT 设备地址 总线内须唯一 */
#define CFG_ZDT_SLOT2_ADDR             0x03U

/** @brief 右前轮的逻辑正转对应的电机协议方向 */
#define CFG_ZDT_SLOT2_DIR              ZDT_DIR_CCW

/** @brief 右后轮是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT3_PRESENT          1U

/** @brief 右后轮 ZDT 设备地址 总线内须唯一 */
#define CFG_ZDT_SLOT3_ADDR             0x04U

/** @brief 右后轮的逻辑正转对应的电机协议方向 */
#define CFG_ZDT_SLOT3_DIR              ZDT_DIR_CCW

/** @brief 机械臂 X 轴对应的逻辑槽位 */
#define CFG_ZDT_X_SLOT                4U

/** @brief 机械臂 X 轴是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT4_PRESENT         1U

/** @brief 机械臂 X 轴的 ZDT 地址 总线内须唯一 */
#define CFG_ZDT_SLOT4_ADDR            0x05U

/** @brief 机械臂 X 轴逻辑正向对应的协议方向 初值沿用工程一 */
#define CFG_ZDT_SLOT4_DIR             ZDT_DIR_CCW

/** @brief 机械臂 Z 轴对应的逻辑槽位 */
#define CFG_ZDT_Z_SLOT                5U

/** @brief 机械臂 Z 轴是否装配 一表示接入 零表示跳过 */
#define CFG_ZDT_SLOT5_PRESENT         1U

/** @brief 机械臂 Z 轴的 ZDT 地址 总线内须唯一 */
#define CFG_ZDT_SLOT5_ADDR            0x06U

/** @brief 机械臂 Z 轴逻辑正向对应的协议方向 初值沿用工程一 */
#define CFG_ZDT_SLOT5_DIR             ZDT_DIR_CCW

#endif
