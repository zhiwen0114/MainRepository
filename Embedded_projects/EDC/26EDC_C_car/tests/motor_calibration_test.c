#include "motor_calibration.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

/**
 * @brief 验证按距离换档、无位移超时换档和完成后归零
 */
static void Check_Calibration_Sequence(void)
{
    static const uint8_t pwmStages[2] = {18U, 24U};
    MotorCalibration controller = {0};
    MotorCalibration_Status_s status = {0};
    MotorCalibration_Init_Config_s config = {
        .pwm_stages = pwmStages,
        .stage_count = 2U,
        .stage_distance_count = 10U,
        .maximum_stage_ticks = 3U,
    };

    assert(MotorCalibration_Init(&controller, &config));
    MotorCalibration_Start(&controller);
    MotorCalibration_GetStatus(&controller, &status);
    assert(status.running == 1U);
    assert(status.stage_number == 1U);
    assert(status.command_pwm == 18U);

    /* 两轮绝对增量和累计到10后进入第二档，并清零本档距离和时间。 */
    assert(MotorCalibration_Update(&controller, 2, -3));
    assert(MotorCalibration_Update(&controller, 3, -2));
    MotorCalibration_GetStatus(&controller, &status);
    assert(status.stage_number == 2U);
    assert(status.command_pwm == 24U);
    assert(status.stage_distance_count == 0U);

    /* 第二档完全没有编码器增量，达到3个周期后也必须安全结束。 */
    assert(MotorCalibration_Update(&controller, 0, 0));
    assert(MotorCalibration_Update(&controller, 0, 0));
    assert(!MotorCalibration_Update(&controller, 0, 0));
    MotorCalibration_GetStatus(&controller, &status);
    assert(status.running == 0U);
    assert(status.finished == 1U);
    assert(status.command_pwm == 0U);
}

/**
 * @brief 验证距离和时间都为0时只允许人工停止
 */
static void Check_Manual_Stop_Mode(void)
{
    static const uint8_t pwmStage[1] = {18U};
    MotorCalibration controller = {0};
    MotorCalibration_Status_s status = {0};
    MotorCalibration_Init_Config_s config = {
        .pwm_stages = pwmStage,
        .stage_count = 1U,
        .stage_distance_count = 0U,
        .maximum_stage_ticks = 0U,
    };
    uint16_t update_count;

    assert(MotorCalibration_Init(&controller, &config));
    MotorCalibration_Start(&controller);
    for (update_count = 0U; update_count < 1000U; update_count++) {
        assert(MotorCalibration_Update(&controller, 100, -100));
    }

    MotorCalibration_Stop(&controller);
    MotorCalibration_GetStatus(&controller, &status);
    assert(status.running == 0U);
    assert(status.finished == 0U);
    assert(status.command_pwm == 0U);
}

int main(void)
{
    Check_Calibration_Sequence();
    Check_Manual_Stop_Mode();
    puts("motor calibration: all tests passed");
    return 0;
}
