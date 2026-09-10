/**
 ******************************************************************************
 * @file    line_tracker.h
 * @author  Xun Wei
 * @brief   八路黑线位置解算模块结构体与接口声明
 * @note    本文件属于 module 层，只处理调用者提供的灰度数组，不依赖具体传感器、
 *          MCU、任务或执行机构。输入通道必须按车体左侧到右侧排列。
 ******************************************************************************
 */

#ifndef LINE_TRACKER_H
#define LINE_TRACKER_H

#include <stdint.h>

#define LINE_TRACKER_CHANNEL_COUNT 8U /**< 固定灰度通道数量，通道0在车体左侧，通道7在车体右侧 */

/**
 * @brief 八路黑线位置解算状态码
 */
typedef enum
{
    LINE_TRACKER_STATUS_OK = 0U,             /**< 位置解算成功 */
    LINE_TRACKER_STATUS_NULL = 1U,           /**< 实例、配置、输入或输出指针为空 */
    LINE_TRACKER_STATUS_INVALID_CONFIG = 2U, /**< 标定值、强度死区或最小有效总强度非法 */
    LINE_TRACKER_STATUS_NOT_INIT = 3U,       /**< 运行实例尚未初始化 */
    LINE_TRACKER_STATUS_LOST_LINE = 4U       /**< 黑线总强度低于配置阈值，当前视为丢线 */
} LineTracker_Status_e;

/**
 * @brief 八路黑线位置解算初始化配置单
 */
typedef struct
{
    uint16_t black_values[LINE_TRACKER_CHANNEL_COUNT]; /**< 各通道黑色标定值，范围0..4095 */
    uint16_t white_values[LINE_TRACKER_CHANNEL_COUNT]; /**< 各通道白色标定值，范围0..4095且必须大于对应黑色值 */
    float line_strength_deadband;                      /**< 黑线强度死区，范围[0,1)，死区以上重新映射到0..1 */
    float lost_line_min_total_strength;                /**< 丢线判定最小总强度，范围(0,8]，低于该值返回丢线 */
} LineTracker_Init_Config_s;

/**
 * @brief 八路黑线位置解算运行实例
 * @note  实例内存由调用者持有，初始化后可长期使用；成员属于模块运行状态，调用者不应直接修改。
 */
typedef struct
{
    uint16_t black_values[LINE_TRACKER_CHANNEL_COUNT]; /**< 各通道黑色标定值内部副本，范围0..4095 */
    uint16_t white_values[LINE_TRACKER_CHANNEL_COUNT]; /**< 各通道白色标定值内部副本，范围0..4095 */
    float line_strength_deadband;                      /**< 黑线强度死区内部副本，范围[0,1) */
    float lost_line_min_total_strength;                /**< 丢线判定最小总强度，范围(0,8] */
    uint8_t is_initialized;                            /**< 0表示未初始化，非0表示配置有效且允许计算 */
} LineTrackerInstance;

/**
 * @brief 八路黑线位置解算输出
 */
typedef struct
{
    float line_strength[LINE_TRACKER_CHANNEL_COUNT]; /**< 各通道黑线强度，范围0..1 */
    float total_strength;                            /**< 八路黑线强度总和，范围0..8 */
    float position;                                  /**< 黑线加权位置，范围-3.5..3.5，负值在左、正值在右 */
} LineTracker_Output_s;

/**
 * @brief  初始化八路黑线位置解算实例
 * @param  instance 调用者持有的运行实例指针，不允许为空
 * @param  config 初始化配置单，只读且仅在调用期间访问，不允许为空
 * @retval LINE_TRACKER_STATUS_OK表示初始化成功
 * @retval LINE_TRACKER_STATUS_NULL表示实例或配置指针为空
 * @retval LINE_TRACKER_STATUS_INVALID_CONFIG表示标定值或丢线阈值非法
 * @note   初始化时复制配置，config在返回后可失效；任一通道必须满足white>black，
 *         黑线强度死区必须位于[0,1)。
 */
uint8_t LineTracker_Init(
    LineTrackerInstance* instance,
    const LineTracker_Init_Config_s* config);

/**
 * @brief  根据八路灰度值计算白底黑线的位置
 * @param  instance 已初始化的运行实例指针，不允许为空
 * @param  values 八路灰度输入，按车体左侧到右侧排列，范围0..4095，仅在调用期间读取
 * @param  output 调用者持有的输出指针，不允许为空，函数返回时写入本次归一化结果
 * @retval LINE_TRACKER_STATUS_OK表示取得有效黑线位置
 * @retval LINE_TRACKER_STATUS_NULL表示实例、输入或输出指针为空
 * @retval LINE_TRACKER_STATUS_NOT_INIT表示实例尚未初始化
 * @retval LINE_TRACKER_STATUS_LOST_LINE表示总黑线强度低于阈值，position保持为0
 * @note   通道固定权重为-3.5到+3.5；输入先按黑白值归一化并限幅到0..1，
 *         再移除配置的弱响应死区并重新映射。
 */
uint8_t LineTracker_Calculate(
    LineTrackerInstance* instance,
    const uint16_t values[LINE_TRACKER_CHANNEL_COUNT],
    LineTracker_Output_s* output);

#endif /* LINE_TRACKER_H */
