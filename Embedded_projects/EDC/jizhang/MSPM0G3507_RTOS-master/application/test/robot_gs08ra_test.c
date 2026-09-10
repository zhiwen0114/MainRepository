/**
 ******************************************************************************
 * @file    robot_gs08ra_test.c
 * @author  Xun Wei
 * @brief   GS08RA application 调试期连续采样统计入口实现
 * @note    本文件属于 application 层，按源码选择的单一表面自动完成1000次成功扫描统计。
 ******************************************************************************
 */

#include "robot_gs08ra_test.h"

#include <string.h>

#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "bsp_time.h"

volatile Robot_GS08RA_Test_State_s
    robot_gs08ra_test_state = {0}; /**< 调试期变量：GS08RA连续采样统计板上观察状态 */

/**
 * @brief  填充一个 GS08RA 调试期选通引脚输出配置
 * @param  config GPIO BSP 初始化配置单输出指针，调用期间必须有效且不允许为空
 * @param  pin 逐飞 GPIO 引脚枚举
 */
static void Robot_GS08RA_Test_Fill_Select_Config(
    BSP_GPIO_Init_Config_s* config,
    gpio_pin_enum pin)
{
    config->pin = pin;
    config->direction = GPO;
    config->initial_level = GPIO_LOW;
    config->mode = GPO_PUSH_PULL;
}

/**
 * @brief  重置调试期连续采样统计状态
 * @note   由初始化入口在调度器启动前调用；最小值先置为UINT16_MAX，等待首个成功样本刷新。
 */
static void Robot_GS08RA_Test_Reset_Statistics(void)
{
    uint8_t channel = 0U;

    memset((void*)&robot_gs08ra_test_state, 0, sizeof(robot_gs08ra_test_state));
    robot_gs08ra_test_state.target_surface =
        (uint8_t)ROBOT_GS08RA_TEST_TARGET_SURFACE;
    for (channel = 0U; channel < GS08RA_CHANNEL_COUNT; channel++)
    {
        robot_gs08ra_test_state.min_values[channel] = UINT16_MAX;
    }
}

/**
 * @brief  完成调试期连续采样统计和通过判定
 * @note   只在成功样本数达到ROBOT_GS08RA_TEST_SAMPLE_COUNT时调用。
 */
static void Robot_GS08RA_Test_Finalize_Statistics(void)
{
    uint8_t channel = 0U;
    uint8_t pass_mask = 0U;

    for (channel = 0U; channel < GS08RA_CHANNEL_COUNT; channel++)
    {
        robot_gs08ra_test_state.mean_values[channel] =
            (uint16_t)(robot_gs08ra_test_state.sum_values[channel] / ROBOT_GS08RA_TEST_SAMPLE_COUNT);
        robot_gs08ra_test_state.range_values[channel] =
            (uint16_t)(robot_gs08ra_test_state.max_values[channel] - robot_gs08ra_test_state.min_values[channel]);

        if ((robot_gs08ra_test_state.min_values[channel] <= robot_gs08ra_test_state.mean_values[channel]) && (robot_gs08ra_test_state.mean_values[channel] <= robot_gs08ra_test_state.max_values[channel]))
        {
            pass_mask |= (uint8_t)(1U << channel);
        }
    }

    robot_gs08ra_test_state.complete_us = BSP_Time_Get_Us();
    if (robot_gs08ra_test_state.complete_us >= robot_gs08ra_test_state.first_sample_us)
    {
        robot_gs08ra_test_state.elapsed_us =
            robot_gs08ra_test_state.complete_us - robot_gs08ra_test_state.first_sample_us;
    }
    robot_gs08ra_test_state.statistics_pass_mask = pass_mask;
    robot_gs08ra_test_state.test_passed =
        ((pass_mask == 0xFFU) && (robot_gs08ra_test_state.scan_error_count == 0U)) ? 1U : 0U;
    robot_gs08ra_test_state.test_complete = 1U;
}

/**
 * @brief  初始化GS08RA application调试期连续采样统计入口
 * @note   调试期接口：注入S0=B22、S1=B11、S2=B26和OUT=ADC0_CH5_B24配置；
 *         按ROBOT_GS08RA_TEST_TARGET_SURFACE自动准备一次1000样本采集，
 *         采样统计验收后应删除或恢复为正式application。
 */
void Robot_GS08RA_Test_Init(void)
{
    GS08RA_Init_Config_s config = {0};

    Robot_GS08RA_Test_Reset_Statistics();
    Robot_GS08RA_Test_Fill_Select_Config(&config.s0_config, B22);
    Robot_GS08RA_Test_Fill_Select_Config(&config.s1_config, B11);
    Robot_GS08RA_Test_Fill_Select_Config(&config.s2_config, B26);

    config.adc_config.adc_pin = ADC0_CH5_B24;
    config.adc_config.resolution = BSP_ADC_RESOLUTION_12BIT;
    config.mean_count = ROBOT_GS08RA_TEST_ADC_MEAN_COUNT;

    robot_gs08ra_test_state.init_status = GS08RA_Init(&config);
    if (robot_gs08ra_test_state.init_status != GS08RA_STATUS_OK)
    {
        robot_gs08ra_test_state.test_complete = 1U;
    }
}

/**
 * @brief  更新GS08RA application调试期连续采样统计
 * @note   调试期接口：由application周期任务调用，只累计成功扫描，达到1000次后停止采样；
 *         采样统计验收后应删除或恢复为正式application。
 */
void Robot_GS08RA_Test_Update(void)
{
    uint16_t values[GS08RA_CHANNEL_COUNT] = {0};
    uint8_t channel = 0U;

    if ((robot_gs08ra_test_state.init_status != GS08RA_STATUS_OK) || (robot_gs08ra_test_state.test_complete != 0U))
    {
        return;
    }

    robot_gs08ra_test_state.scan_status = GS08RA_Scan_Read(values);
    if (robot_gs08ra_test_state.scan_status != GS08RA_STATUS_OK)
    {
        if (robot_gs08ra_test_state.scan_error_count == 0U)
        {
            robot_gs08ra_test_state.first_error_sample_index =
                robot_gs08ra_test_state.sample_count;
            robot_gs08ra_test_state.first_error_status =
                robot_gs08ra_test_state.scan_status;
        }
        robot_gs08ra_test_state.scan_error_count++;
        return;
    }

    if (robot_gs08ra_test_state.sample_count == 0U)
    {
        robot_gs08ra_test_state.first_sample_us = BSP_Time_Get_Us();
    }

    for (channel = 0U; channel < GS08RA_CHANNEL_COUNT; channel++)
    {
        robot_gs08ra_test_state.latest_values[channel] = values[channel];
        if (values[channel] < robot_gs08ra_test_state.min_values[channel])
        {
            robot_gs08ra_test_state.min_values[channel] = values[channel];
        }
        if (values[channel] > robot_gs08ra_test_state.max_values[channel])
        {
            robot_gs08ra_test_state.max_values[channel] = values[channel];
        }
        robot_gs08ra_test_state.sum_values[channel] += values[channel];
    }
    robot_gs08ra_test_state.sample_count++;

    if (robot_gs08ra_test_state.sample_count >= ROBOT_GS08RA_TEST_SAMPLE_COUNT)
    {
        Robot_GS08RA_Test_Finalize_Statistics();
    }
}
