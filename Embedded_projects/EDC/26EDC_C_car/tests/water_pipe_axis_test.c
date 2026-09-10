#include "water_pipe_axis.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

/** @brief 浮点标定值只要求达到显示和控制所需精度。 */
static bool IsNear(float actual, float expected, float tolerance)
{
    return fabsf(actual - expected) <= tolerance;
}

int main(void)
{
    /* 验证实测标定点、方向符号和机械保护范围。 */
    assert(IsNear(WaterPipeAxis_PulsesToTravelMm(300), 6.3f, 0.001f));
    assert(IsNear(WaterPipeAxis_PulsesToTravelMm(-100), -2.1f, 0.001f));
    assert(IsNear(WaterPipeAxis_PulsesToAngleDegrees(300), 1.641f, 0.002f));
    assert(IsNear(WaterPipeAxis_PulsesToAngleDegrees(700), 3.830f, 0.002f));

    /* 电机轴角度按6400脉冲一整圈换算，正负方向保持一致。 */
    assert(IsNear(WaterPipeAxis_MotorPulsesToAngleDegrees(1600),
                  90.0f,
                  0.001f));
    assert(WaterPipeAxis_MotorAngleDegreesToPulses(25.0f) == 444);
    assert(WaterPipeAxis_MotorAngleDegreesToPulses(-25.0f) == -444);

    /* 验证E0 36编码器计数与32细分命令脉冲之间的双向等比例换算。 */
    assert(WaterPipeAxis_EncoderCountsToPulses(65536) == 6400);
    assert(WaterPipeAxis_EncoderCountsToPulses(-65536) == -6400);
    assert(WaterPipeAxis_EncoderCountsToPulses(2560) == 250);
    assert(WaterPipeAxis_EncoderCountsToPulses(-2560) == -250);

    assert(WaterPipeAxis_IsWithinHardLimit(700));
    assert(WaterPipeAxis_IsWithinHardLimit(-700));
    assert(!WaterPipeAxis_IsWithinHardLimit(701));
    assert(!WaterPipeAxis_IsWithinHardLimit(-701));

    /* 自动控制目标先限制在正负300脉冲的小角度工作区。 */
    assert(WaterPipeAxis_ClampControlTarget(500) == 300);
    assert(WaterPipeAxis_ClampControlTarget(-500) == -300);
    assert(WaterPipeAxis_ClampControlTarget(120) == 120);

    puts("water_pipe_axis_test: PASS");
    return 0;
}
