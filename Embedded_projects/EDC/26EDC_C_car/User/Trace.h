#ifndef __TRACE_H
#define __TRACE_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 八路循迹传感器的线路状态
 */
typedef enum
{
    TRACE_LINE_STATUS_VALID = 0,          /**< 检测到一段连续黑线，位置数据有效 */
    TRACE_LINE_STATUS_LOST,               /**< 八路均为白色，未检测到黑线 */
    TRACE_LINE_STATUS_ALL_BLACK,          /**< 八路均为黑色，不作为普通弧线处理 */
    TRACE_LINE_STATUS_DISCONTINUOUS,      /**< 检测到多段分离黑线，位置存在歧义 */
    TRACE_LINE_STATUS_COMMUNICATION_ERROR /**< I2C 读取失败，传感器数据无效 */
} Trace_Line_Status_e;

/**
 * @brief 八路循迹传感器解码结果
 */
typedef struct
{
    uint8_t raw_data;              /**< 模块原始位图，X1=bit7、X8=bit0 */
    uint8_t active_sensors;        /**< 黑线有效位图，1 表示对应探头检测到黑线 */
    uint8_t active_count;          /**< 检测到黑线的探头数量，范围 0~8 */
    uint8_t segment_count;         /**< 连续黑线段数量，范围 0~4 */
    float position;                /**< 线路位置，X1=-3.5、X8=+3.5，单位为探头间距 */
    Trace_Line_Status_e status;    /**< 当前线路状态 */
} Trace_Result_s;

extern volatile uint8_t gTraceRawData;
extern volatile float gTraceLineError;

/** @brief 红外模块I2C通信失败总次数，便于调试器和后续遥测诊断 */
extern volatile uint32_t gTraceCommunicationErrorCount;

bool Trace_ReadSensors(uint8_t *sensorBits);
bool Trace_DecodeSensorBits(uint8_t rawData, Trace_Result_s *result);
bool Trace_Update(void);
void Trace_GetLastResult(Trace_Result_s *result);
bool Trace_ShowOnOLED(void);

#endif
