//
// Created by YZW on 2026/5/14.
//

#ifndef __ENCODER_H
#define __ENCODER_H

#include "tim.h"
#include "main.h"
#include "stm32f1xx_hal_tim.h"

int Read_Encoder(uint8_t timer_id);
float Encoder_To_APRS (int32_t encode);
#endif