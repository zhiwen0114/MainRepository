//
// Created by YZW on 2026/7/25.
//

#ifndef GM6020_PID_DJ_MOTOR_H
#define GM6020_PID_DJ_MOTOR_H

#include "../Core/Inc/main.h"
#include "../BSP/can_bus.h"

#define DJ_MOTOR_ENCODER_COUNTS 8192.0F
#define DJ_MOTOR_PI             3.14159265F
#define DJ_MOTOR_TWO_PI         (2.0F * DJ_MOTOR_PI)

#define DJ_MOTOR_CAN_ID       0x1FEU
#define DJ_MOTOR_MASTER_ID    0x205U

#define DJ_MOTOR_Angle_MAX 3.14159
#define DJ_MOTOR_Angle_MIN (-DJ_MOTOR_Angle_MAX)
#define DJ_MOTOR_TC_MAX   3
#define DJ_MOTOR_TC_MIN  (-DJ_MOTOR_TC_MAX)
//Torque Current转矩电流
//Torque Constant转矩常数，单位 N·m/A
#define DJ_MOTOR_TorCons 0.741

#define DJ_MOTOR_T_MAX  (DJ_MOTOR_TC_MAX*DJ_MOTOR_TorCons)
#define DJ_MOTOR_T_MIN  (-DJ_MOTOR_T_MAX)

/**
 * @brief 大疆电机反馈数据。
 *
 * 该结构体保存已经完成协议解析的物理量，
 * 全部采用标准国际单位制
 * 供主循环、串口显示和后续PID模块使用。
 *
 */
typedef struct
{
    /**
     * 反馈帧中的电机ID
     * 当前电机为0x205
     */
    uint16_t motor_id;
    /**
     * 位置，单位为rad。
     */
    float position_rad;
    /**
     * 速度，单位为rad/s。
     */
    float velocity_rad_s;
    /**
     * 转矩电流，单位为A。
     */
    float TorCur_A;
    /*
     * 电机温度，单位为摄氏度。
     */
    float motor_temperature_c;
    /*
     * 对应的CAN接收序号。
     * 用于判断该反馈是否为新数据。
     */
    uint32_t sequence;
} DjMotor_Feedback;

/**
 * @brief 解析一帧大疆电机反馈。
 *
 * @param frame    CanBus模块提供的原始CAN帧。
 * @param feedback 用于保存解析结果的结构体。
 *
 * @return true表示帧ID正确且解析成功；
 *         false表示参数无效或不是本电机反馈帧。
 */
bool DjMotor_ParseFeedback(
    const CanBus_RxFrame *frame,
    DjMotor_Feedback *feedback);

HAL_StatusTypeDef DjMotor_SendTorqueNm(
    FDCAN_HandleTypeDef *hfdcan,
    float target_torque_nm);


#endif //GM6020_PID_DJ_MOTOR_H