//
// Created by YZW on 2026/5/14.
//
#include "encoder.h"

//timerid：定时器编号，支持的值为3(TIM3)或4(TIM4）
//int：返回读取到的编码器计数值（短整型转换后的有符号值），
int Read_Encoder(uint8_t timer_id) {
    int32_t encode;
    if (timer_id == 3) {
        //读取TIM3的计数值并转换为短整型（保留符号，支持正反转）
        encode = (int16_t)(__HAL_TIM_GET_COUNTER(&htim3));
        __HAL_TIM_SET_COUNTER(&htim3, 0); //读后清零以便下次计数
    }else if (timer_id == 4) {
        //读取TIM4的计数值并转换为短整型（保留符号，支持正反转）
        encode = (int16_t)(__HAL_TIM_GET_COUNTER(&htim4));
        __HAL_TIM_SET_COUNTER(&htim4, 0); //读后清零以便下次计数
    }else
        encode = 0; //无效编号返回0
    return encode;
}

float ratio = 9.6;
float Encoder_To_APRS (int32_t encode) {
    float PRS = 360*10* encode / ratio /44 ;
    return PRS ;
}