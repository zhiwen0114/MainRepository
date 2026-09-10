/**
 ******************************************************************************
 * @file    robot_def.h
 * @author  Xun Wei
 * @brief   应用层共享消息类型定义
 * @note    本文件属于application层，仅保存跨应用模块共享的数据结构与话题名称。
 ******************************************************************************
 */

#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#define INS_MESSAGE_TOPIC_NAME "ins" /**< 正式INS输出在消息中心使用的话题名称 */

/**
 * @brief INS正式输出及消息载荷
 * @note  字段顺序固定为YAWTOTAL、PITCH、ROLL、机体X/Y/Z三轴角速度，长度应为24 byte。
 */
typedef struct
{
    float yaw_total_deg;    /**< 连续累计Yaw，单位deg */
    float pitch_deg;        /**< 绕机体Y轴的ZYX欧拉Pitch，单位deg */
    float roll_deg;         /**< 绕机体X轴的ZYX欧拉Roll，单位deg */
    float body_gyro_dps[3]; /**< 机体X/Y/Z轴零偏修正角速度，单位deg/s */
} INS_Output_s;

#endif /* ROBOT_DEF_H */
