//
// Created by YZW on 2026/7/20.
//

#include "dm_motor.h"
#include "../BSP/can_bus.h"

/**
 * @brief 发送达妙电机使能命令。
 *
 * 根据 DM-J4340-2EC V1.1 使用说明书 V1.2 第 15 页，使能帧的
 * 前 7 字节均为 0xFF，最后一个字节为 0xFC，帧 ID 使用 CAN_ID。
 */
HAL_StatusTypeDef DmMotor_Enable(FDCAN_HandleTypeDef *hfdcan)
{
    static const uint8_t enable_data[8] = {
        0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFC
    };

    return CanBus_SendStandardFrame(
        hfdcan,
        DM_MOTOR_CAN_ID,
        enable_data);
}

/**
 * @brief 发送达妙电机失能命令。
 *
 * 失能帧与使能帧只有最后一个字节不同：使能为 0xFC，失能为 0xFD。
 * 两条命令都发送到当前电机的 CAN_ID（0x005）。
 */
HAL_StatusTypeDef DmMotor_Disable(FDCAN_HandleTypeDef *hfdcan)
{
    static const uint8_t disable_data[8] = {
        0xFF, 0xFF, 0xFF, 0xFF,
        0xFF, 0xFF, 0xFF, 0xFD
    };

    return CanBus_SendStandardFrame(
        hfdcan,
        DM_MOTOR_CAN_ID,
        disable_data) ;
}


/*
 * 把浮点数转换为uint
 */
static uint16_t DmMotor_FloatToUint(
    float value,
    float min_value,
    float max_value,
    uint8_t bits)
{
    uint32_t max_integer;

    if ((max_value <= min_value) ||
        (bits==0U)) {
        return 0U;
    }
    //限幅
    if (value < min_value)
    {
        value = min_value;
    }
    else if (value > max_value)
    {
        value = max_value;
    }

    //最大宽度等于2的bits次方-1
    max_integer = (1UL << bits) - 1UL;

    return (uint16_t)(
        (value - min_value)
        * (float)max_integer
        / (max_value - min_value));
}

/**
 * @brief 将MIT协议定点整数反向转换为浮点物理量。
 *
 * 发送映射为：
 *
 * uint = (value - min) / (max - min) * max_uint
 *
 * 因此接收时反向计算：
 * value = uint / max_uint * (max - min) + min
 */
static float DmMotor_UintToFloat(
    uint16_t value,
    float min_value,
    float max_value,
    uint8_t bits) {

    uint32_t max_integer;
    if ((max_value <= min_value) ||
        (bits==0U)) {
        return 0.0f;
        }

    max_integer = (1UL << bits) - 1UL;
    //限幅
    if ((uint32_t) value > max_integer) {
        value = max_integer;
    }

    return (
        ( (float)value/(float)max_integer )
        * ( max_value - min_value ) + min_value
    );
}

/**
 * @brief 解析一帧达妙电机反馈数据。
 */
bool DmMotor_ParseFeedback(
    const CanBus_RxFrame *frame,
    DmMotor_Feedback *feedback)
{
    uint16_t position_int;
    uint16_t velocity_int;
    uint16_t torque_int;
    uint8_t status_byte;

    if ((frame == NULL) ||
        (feedback == NULL))
    {
        return false;
    }

    /*
     * 反馈帧必须来自Master ID。
     * 当前电机的Master ID为0x015。
     */
    if (frame->identifier != DM_MOTOR_MASTER_ID)
    {
        return false;
    }

    status_byte = frame->data[0];

    /*
     * 当前CAN_ID为0x005，处于低4位。
     * 高4位保存错误码。
     */
    feedback->motor_id = status_byte & 0x0FU;
    feedback->error_code = status_byte >> 4;

    /*
     * 位置：D[1]为高字节，D[2]为低字节。
     */
    position_int = ((uint16_t)frame->data[1] << 8)
                 | frame->data[2];

    /*
     * 速度占12位：
     * D[3]保存高8位；
     * D[4]高4位保存速度低4位。
     */
    velocity_int = ((uint16_t)frame->data[3] << 4)
                 | (frame->data[4] >> 4);

    /*
     * 扭矩占12位：
     * D[4]低4位保存扭矩高4位；
     * D[5]保存扭矩低8位。
     */
    torque_int = ((uint16_t)(frame->data[4] & 0x0FU) << 8)
               | frame->data[5];

    feedback->position_rad = DmMotor_UintToFloat(
        position_int,
        DM_MOTOR_P_MIN,
        DM_MOTOR_P_MAX,
        16U);

    feedback->velocity_rad_s = DmMotor_UintToFloat(
        velocity_int,
        DM_MOTOR_V_MIN,
        DM_MOTOR_V_MAX,
        12U);

    feedback->torque_nm = DmMotor_UintToFloat(
        torque_int,
        DM_MOTOR_T_MIN,
        DM_MOTOR_T_MAX,
        12U);

    feedback->mos_temperature_c =
        (float)frame->data[6];

    feedback->rotor_temperature_c =
        (float)frame->data[7];

    feedback->sequence = frame->sequence;

    return true;
}


HAL_StatusTypeDef DmMotor_SendMit(
    FDCAN_HandleTypeDef *hfdcan,
    float target_velocity,
    float velocity_kd,
    float target_torque) {

    uint16_t p_int;
    uint16_t v_int;
    uint16_t kp_int;
    uint16_t kd_int;
    uint16_t torque_int;
    uint8_t data[8];

    p_int = DmMotor_FloatToUint(
        0.0F,
        DM_MOTOR_P_MIN,
        DM_MOTOR_P_MAX,
        16U);

    v_int = DmMotor_FloatToUint(
        target_velocity,
        DM_MOTOR_V_MIN,
        DM_MOTOR_V_MAX,
        12U);

    kp_int = DmMotor_FloatToUint(
        0.0F,
        DM_MOTOR_KP_MIN,
        DM_MOTOR_KP_MAX,
        12U);

    kd_int = DmMotor_FloatToUint(
        velocity_kd,
        DM_MOTOR_KD_MIN,
        DM_MOTOR_KD_MAX,
        12U);

    torque_int = DmMotor_FloatToUint(
       target_torque,
       DM_MOTOR_T_MIN,
       DM_MOTOR_T_MAX,
       12U);

    data[0] = (uint8_t)(p_int >> 8);
    data[1] = (uint8_t)(p_int & 0xFFU);

    data[2] = (uint8_t)(v_int >> 4) ;
    data[3] = (uint8_t)(
        (v_int & 0x0FU)<<4 |
        ( (kp_int >> 8) & 0x0FU )
        );
    data[4] = (uint8_t)(kp_int & 0xFFU);

    data[5] = (uint8_t)( kd_int >> 4 );
    data[6] = (uint8_t)(
        (kd_int & 0x0FU)<<4 |
        ( (torque_int >> 8) & 0x0FU )
        );
    data[7] = (uint8_t)(torque_int & 0xFFU);

    return CanBus_SendStandardFrame(
        hfdcan,
        DM_MOTOR_CAN_ID,
        data);
}

