#include "motor.h"


void motor_Left_P(void)
{
    DL_GPIO_setPins(OUT_PUT_BIN_1_PORT, OUT_PUT_BIN_1_PIN);
    DL_GPIO_clearPins(OUT_PUT_BIN_2_PORT, OUT_PUT_BIN_2_PIN);
}

void motor_Left_N(void)
{
    DL_GPIO_setPins(OUT_PUT_BIN_2_PORT, OUT_PUT_BIN_2_PIN);
    DL_GPIO_clearPins(OUT_PUT_BIN_1_PORT, OUT_PUT_BIN_1_PIN);
}



void motor_Right_P(void)
{
    DL_GPIO_setPins(OUT_PUT_AIN_1_PORT, OUT_PUT_AIN_1_PIN);
    DL_GPIO_clearPins(OUT_PUT_AIN_2_PORT, OUT_PUT_AIN_2_PIN);
}



void motor_Right_N(void)
{
    DL_GPIO_setPins(OUT_PUT_AIN_2_PORT, OUT_PUT_AIN_2_PIN);
    DL_GPIO_clearPins(OUT_PUT_AIN_1_PORT, OUT_PUT_AIN_1_PIN);
}

void motor_Set_Right(int8_t PWM)
{
    if (PWM > 0)
    {
        motor_Right_P();
    }
    else if(PWM < 0)
    {
        motor_Right_N();
        PWM *= -1;
    }

    if (PWM > 100)
    {
        PWM = 100;
    }

    DL_Timer_setCaptureCompareValue(PWM_0_INST, (uint8_t)PWM, GPIO_PWM_0_C0_IDX);

}



void motor_Set_Left(int8_t PWM)
{

    if (PWM > 0)
    {
        motor_Left_P();
    }
    else if(PWM < 0)
    {
        motor_Left_N();
        PWM *= -1;
    }

    if (PWM > 100)
    {
        PWM = 100;
    }

    DL_Timer_setCaptureCompareValue(PWM_0_INST, (uint8_t)PWM, GPIO_PWM_0_C1_IDX);

}

/**
 * @brief 对左右轮执行TB6612主动短路制动
 * @note TB6612在STBY有效且同一通道的IN1、IN2同时为高时进入Short brake。
 *       先清零PWM可避免方向脚切换瞬间继续施加驱动力；方向脚保持同高后，
 *       后续普通零PWM调用不会解除终点制动状态。
 */
void motor_Brake_All(void)
{
    DL_Timer_setCaptureCompareValue(PWM_0_INST, 0U, GPIO_PWM_0_C0_IDX);
    DL_Timer_setCaptureCompareValue(PWM_0_INST, 0U, GPIO_PWM_0_C1_IDX);

    DL_GPIO_setPins(OUT_PUT_AIN_1_PORT, OUT_PUT_AIN_1_PIN);
    DL_GPIO_setPins(OUT_PUT_AIN_2_PORT, OUT_PUT_AIN_2_PIN);
    DL_GPIO_setPins(OUT_PUT_BIN_1_PORT, OUT_PUT_BIN_1_PIN);
    DL_GPIO_setPins(OUT_PUT_BIN_2_PORT, OUT_PUT_BIN_2_PIN);
}

