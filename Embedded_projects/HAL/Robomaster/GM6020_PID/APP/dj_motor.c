//
// Created by YZW on 2026/7/25.
//

#include "dj_motor.h"
#include "../BSP/can_bus.h"

/**
 * @brief 解析一帧大疆电机反馈数据。
 */
bool DjMotor_ParseFeedback(
    const CanBus_RxFrame *frame,
    DjMotor_Feedback *feedback)
{
    uint16_t angle_int;

    if ((frame == NULL) ||
        (feedback == NULL))
    {
        return false;
    }

    /*
     * 反馈帧必须来自Master ID。
     * 当前电机的Master ID为0x015。
     */
    if (frame->identifier != DJ_MOTOR_MASTER_ID)
    {
        return false;
    }

    /*
     * 位置：D[1]为高字节，D[2]为低字节。
     */
    angle_int = ((uint16_t)frame->data[0] << 8)
                 | frame->data[1];
    /*
     * 速度占16位：
     * D[3]保存高8位；
     * D[4]保存速度低8位。
     */
    uint16_t velocity_raw = ((uint16_t)frame->data[2] << 8)
                 | frame->data[3] ;
    /*
     * 转矩电流：D[4]为高字节，D[5]为低字节。
     */
    uint16_t torCur_raw = ((uint16_t)frame->data[4] << 8)
                 | frame->data[5];

    feedback->position_rad = ((float)angle_int * DJ_MOTOR_TWO_PI /
     DJ_MOTOR_ENCODER_COUNTS) - DJ_MOTOR_PI;

    int16_t velocity_int = (int16_t)velocity_raw;
    int16_t torCur_int   = (int16_t)torCur_raw;

    feedback->velocity_rad_s = velocity_int*DJ_MOTOR_PI/30;

    feedback->TorCur_A = (float)torCur_int /16384 *3;

    feedback->motor_temperature_c =
        (float)frame->data[6];

    feedback->sequence = frame->sequence;
    return true;
}

HAL_StatusTypeDef DjMotor_SendTorqueNm(
    FDCAN_HandleTypeDef *hfdcan,
    float target_torque_nm){

    float target_torCur =target_torque_nm / DJ_MOTOR_TorCons;

    if(target_torCur < -3.0F) target_torCur = -3.0F;
    if(target_torCur > 3.0F) target_torCur = 3.0F;

    int16_t torCur_int = (int16_t) (target_torCur*16384/3);

    uint8_t data[8] = {0};

    //编码负数时先转换到无符号位模式，避免对负数右移
    uint16_t current_raw = (uint16_t)torCur_int;

    data[0] = (uint8_t)(current_raw >> 8);
    data[1] = (uint8_t)(current_raw & 0xFFU);

    return CanBus_SendStandardFrame(
        hfdcan,
        DJ_MOTOR_CAN_ID,
        data);
}