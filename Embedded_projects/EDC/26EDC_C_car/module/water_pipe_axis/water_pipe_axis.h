#ifndef WATER_PIPE_AXIS_H
#define WATER_PIPE_AXIS_H

#include <stdbool.h>
#include <stdint.h>

/** @brief 水管转轴到齿条作用点的实测长度，单位mm。 */
#define WATER_PIPE_AXIS_ARM_LENGTH_MM             (220.0f)

/** @brief 标定时300脉冲使齿条移动6.3mm。 */
#define WATER_PIPE_AXIS_CALIBRATION_PULSES        (300)
#define WATER_PIPE_AXIS_CALIBRATION_TRAVEL_MM     (6.3f)

/** @brief 1.8度电机在32细分下，每转一圈需要的串口位置脉冲数。 */
#define WATER_PIPE_AXIS_MOTOR_PULSES_PER_REVOLUTION (6400)

/** @brief Emm驱动器E0 36实时位置中，一整圈对应的编码器计数。 */
#define WATER_PIPE_AXIS_ENCODER_COUNTS_PER_REVOLUTION (65536)

/** @brief 每个输入脉冲对应的齿条直线位移，单位mm。 */
#define WATER_PIPE_AXIS_MM_PER_PULSE              \
    (WATER_PIPE_AXIS_CALIBRATION_TRAVEL_MM /      \
     (float)WATER_PIPE_AXIS_CALIBRATION_PULSES)

/** @brief 机械测试确认的两侧保护范围，平衡零点为0。 */
#define WATER_PIPE_AXIS_HARD_LIMIT_PULSES         (700)

/** @brief 视觉闭环初期使用的保守工作范围，可在联调后单独放宽。 */
#define WATER_PIPE_AXIS_CONTROL_LIMIT_PULSES      (300)

/**
 * @brief 把相对平衡点的脉冲位置换算为齿条位移
 * @param pulses 上升为正、下降为负的脉冲位置
 * @return 齿条位移，单位mm
 */
float WaterPipeAxis_PulsesToTravelMm(int32_t pulses);

/**
 * @brief 把相对平衡点的脉冲位置换算为水管倾角
 * @param pulses 上升为正、下降为负的脉冲位置
 * @return 水管倾角，单位度
 * @note 按齿条位移等于220mm摆臂端点竖直位移计算。
 */
float WaterPipeAxis_PulsesToAngleDegrees(int32_t pulses);

/** @brief 将电机轴位置脉冲换算为相对硬件零点的电机轴角度。 */
float WaterPipeAxis_MotorPulsesToAngleDegrees(int32_t pulses);

/** @brief 将相对硬件零点的电机轴角度换算为位置脉冲。 */
int32_t WaterPipeAxis_MotorAngleDegreesToPulses(float angle_degrees);

/**
 * @brief 把E0 36返回的编码器位置差换算为32细分位置脉冲
 * @param encoder_counts 相对零点的编码器计数，65536计数为一圈
 * @return 等价的电机位置脉冲，6400脉冲为一圈
 * @note 本函数只换算比例并保留符号，机构上下方向由应用层统一处理。
 */
int32_t WaterPipeAxis_EncoderCountsToPulses(int32_t encoder_counts);

/** @brief 判断目标位置是否处于机械保护范围内。 */
bool WaterPipeAxis_IsWithinHardLimit(int32_t target_pulses);

/** @brief 将自动控制目标限制在初期保守工作范围内。 */
int32_t WaterPipeAxis_ClampControlTarget(int32_t target_pulses);

#endif
