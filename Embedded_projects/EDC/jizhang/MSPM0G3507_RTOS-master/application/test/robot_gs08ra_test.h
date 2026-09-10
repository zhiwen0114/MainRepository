/**
 ******************************************************************************
 * @file    robot_gs08ra_test.h
 * @author  Xun Wei
 * @brief   GS08RA application 调试期连续采样统计入口声明
 * @note    本文件属于 application 层，用于按源码选择的表面场景连续采样1000次，
 *          统计八通道最小值、最大值、平均值和波动范围，当前用于通道切换残留测试。
 ******************************************************************************
 */

#ifndef ROBOT_GS08RA_TEST_H
#define ROBOT_GS08RA_TEST_H

#include <stdint.h>

#include "gs08ra.h"

#define ROBOT_GS08RA_TEST_SURFACE_WHITE 0U          /**< 调试期宏：本次固件采集白色表面 */
#define ROBOT_GS08RA_TEST_SURFACE_BLACK 1U          /**< 调试期宏：本次固件采集黑色表面 */
#define ROBOT_GS08RA_TEST_SURFACE_CHANNEL7_BLACK 2U /**< 调试期宏：仅通道7覆盖黑线，通道0保持白色 */

/**
 * @brief 调试期宏：选择本次重新编译烧录后自动采集的表面
 * @note  通道切换残留测试先保持WHITE采集全白，再改为SURFACE_CHANNEL7_BLACK重新编译烧录，
 *        并确保只有物理通道7覆盖黑线、通道0仍位于白色区域。
 */
#define ROBOT_GS08RA_TEST_TARGET_SURFACE ROBOT_GS08RA_TEST_SURFACE_BLACK

#define ROBOT_GS08RA_TEST_SAMPLE_COUNT 1000U /**< 调试期宏：每次固件需要完成的成功八通道扫描数量 */
#define ROBOT_GS08RA_TEST_ADC_MEAN_COUNT 5U  /**< 调试期宏：每个通道一次结果包含的ADC均值采样次数 */

_Static_assert(
    (ROBOT_GS08RA_TEST_TARGET_SURFACE == ROBOT_GS08RA_TEST_SURFACE_WHITE) || (ROBOT_GS08RA_TEST_TARGET_SURFACE == ROBOT_GS08RA_TEST_SURFACE_BLACK) || (ROBOT_GS08RA_TEST_TARGET_SURFACE == ROBOT_GS08RA_TEST_SURFACE_CHANNEL7_BLACK),
    "GS08RA test surface is invalid");

/**
 * @brief GS08RA application 调试期连续采样统计状态
 * @note  调试期结构体：供调试器观察固定表面的1000次采样过程和最终统计结果。
 */
typedef struct
{
    uint16_t latest_values[GS08RA_CHANNEL_COUNT]; /**< 调试期成员：最近一次八路反相灰度值，范围0..4095 */
    uint16_t min_values[GS08RA_CHANNEL_COUNT];    /**< 调试期成员：1000次成功扫描中各通道最小值 */
    uint16_t max_values[GS08RA_CHANNEL_COUNT];    /**< 调试期成员：1000次成功扫描中各通道最大值 */
    uint16_t mean_values[GS08RA_CHANNEL_COUNT];   /**< 调试期成员：1000次成功扫描中各通道整数平均值 */
    uint16_t range_values[GS08RA_CHANNEL_COUNT];  /**< 调试期成员：各通道最大值减最小值 */
    uint32_t sum_values[GS08RA_CHANNEL_COUNT];    /**< 调试期成员：各通道1000次成功扫描累计和 */
    uint64_t first_sample_us;                     /**< 调试期成员：第一次成功扫描完成时间，单位us */
    uint64_t complete_us;                         /**< 调试期成员：第1000次成功扫描完成时间，单位us */
    uint64_t elapsed_us;                          /**< 调试期成员：第一次至第1000次成功扫描的间隔，单位us */
    uint32_t sample_count;                        /**< 调试期成员：成功扫描累计数，完成时固定为1000 */
    uint32_t scan_error_count;                    /**< 调试期成员：扫描失败累计数，通过时应为0 */
    uint32_t first_error_sample_index;            /**< 调试期成员：首次失败前已完成的成功样本数 */
    uint8_t target_surface;                       /**< 调试期成员：0全白、1全黑、2仅通道7黑线 */
    uint8_t init_status;                          /**< 调试期成员：GS08RA_Init返回状态码 */
    uint8_t scan_status;                          /**< 调试期成员：最近一次GS08RA_Scan_Read状态码 */
    uint8_t first_error_status;                   /**< 调试期成员：首次扫描失败状态码，无失败时为0 */
    uint8_t statistics_pass_mask;                 /**< 调试期成员：bit0..bit7为1表示对应通道统计关系正确 */
    uint8_t test_complete;                        /**< 调试期成员：1表示初始化失败或1000次成功扫描已经结束 */
    uint8_t test_passed;                          /**< 调试期成员：1表示统计关系正确且扫描错误为0 */
} Robot_GS08RA_Test_State_s;

extern volatile Robot_GS08RA_Test_State_s robot_gs08ra_test_state; /**< 调试期变量：GS08RA 板上验收观察状态 */

/**
 * @brief  初始化GS08RA application调试期连续采样统计入口
 * @note   调试期接口：注入S0=B22、S1=B11、S2=B26和OUT=ADC0_CH5_B24配置；
 *         按ROBOT_GS08RA_TEST_TARGET_SURFACE自动准备一次1000样本采集，
 *         采样统计验收后应删除或恢复为正式application。
 */
void Robot_GS08RA_Test_Init(void);

/**
 * @brief  更新GS08RA application调试期连续采样统计
 * @note   调试期接口：由application周期任务调用，只累计成功扫描，达到1000次后停止采样；
 *         采样统计验收后应删除或恢复为正式application。
 */
void Robot_GS08RA_Test_Update(void);

#endif /* ROBOT_GS08RA_TEST_H */
