#ifndef __MOTOR_H
#define __MOTOR_H

#include "gpio.h"
#include "tim.h"
#include "stdlib.h"

void Set_pwm(int16_t  motor_left , int16_t  motor_right);

#endif