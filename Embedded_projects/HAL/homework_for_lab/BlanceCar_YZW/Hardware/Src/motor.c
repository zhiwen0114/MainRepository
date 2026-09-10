#include "motor.h"
void Set_pwm(int16_t  motor_left , int16_t  motor_right) {
    //电机限幅
    if (motor_left > 99) motor_left = 99;
    if (motor_left <-99 ) motor_left = -99;
    if (motor_right > 99) motor_right = 99;
    if (motor_right <-99 ) motor_right = -99;

    if (motor_right > 0 ) { //右电机正反转控制
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_SET);
    }
    else {
        HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, GPIO_PIN_RESET);
    }
    //这里其实为了符合逻辑，让电机反转了。因为左右电机方向本来就相反
    //一正转一反转才表现为同向转动

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, abs(motor_right)); //右电机PWM占空比控制

    if (motor_left > 0 ) { //左电机正反转控制
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
    }
    else {
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, abs(motor_left)); //左电机PWM占空比控制
}