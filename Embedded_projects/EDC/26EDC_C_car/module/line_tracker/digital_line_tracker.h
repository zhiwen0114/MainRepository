/**
 ******************************************************************************
 * @file    digital_line_tracker.h
 * @author  Xun Wei
 * @brief   八路数字循迹位置解算模块结构体与接口声明
 * @note    本文件属于 module 层，只处理调用者提供的有效位图，不依赖 MCU、
 *          I2C、任务或电机。bit7 到 bit0 必须依次对应车体左侧到右侧。
 ******************************************************************************
 */

#ifndef DIGITAL_LINE_TRACKER_H
#define DIGITAL_LINE_TRACKER_H

#include <stdint.h>

/**
 * @brief 数字循迹模块接口调用状态
 */
typedef enum
{
    DIGITAL_LINE_TRACKER_STATUS_OK = 0U, /**< 调用成功 */
    DIGITAL_LINE_TRACKER_STATUS_NULL    /**< 输出指针为空 */
} DigitalLineTracker_Status_e;

/**
 * @brief 八路数字循迹线路状态
 */
typedef enum
{
    DIGITAL_LINE_TRACKER_LINE_VALID = 0U,   /**< 检测到一段连续黑线，位置有效 */
    DIGITAL_LINE_TRACKER_LINE_LOST,         /**< 八路均未检测到黑线 */
    DIGITAL_LINE_TRACKER_LINE_ALL_ACTIVE,   /**< 八路均检测到黑线 */
    DIGITAL_LINE_TRACKER_LINE_DISCONTINUOUS /**< 检测到两段或更多分离黑线 */
} DigitalLineTracker_Line_Status_e;

/**
 * @brief 八路数字循迹位置解算结果
 */
typedef struct
{
    uint8_t active_sensors;                 /**< 有效位图，1表示对应探头检测到黑线 */
    uint8_t active_count;                   /**< 有效探头数量，范围0..8 */
    uint8_t segment_count;                  /**< 连续有效线段数量，范围0..4 */
    float position;                         /**< 线路质心位置，范围-3.5..3.5，单位为探头间距 */
    DigitalLineTracker_Line_Status_e status; /**< 当前线路状态 */
} DigitalLineTracker_Result_s;

/**
 * @brief 解析八路数字循迹有效位图
 * @param activeSensors 有效位图，bit7到bit0依次对应X1到X8，1表示检测到黑线
 * @param result 调用者持有的结果指针，不允许为空
 * @retval DIGITAL_LINE_TRACKER_STATUS_OK 解算成功
 * @retval DIGITAL_LINE_TRACKER_STATUS_NULL result为空
 * @note 本函数无硬件依赖和运行状态，可在单片机或宿主机上使用。
 */
uint8_t DigitalLineTracker_Decode(
    uint8_t activeSensors,
    DigitalLineTracker_Result_s *result);

#endif
