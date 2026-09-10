/**
 ******************************************************************************
 * @file    gs08ra.h
 * @author  Xun Wei
 * @brief   GS08RA 八路灰度传感器接口声明
 * @note    本文件属于 module 层，通过 BSP GPIO 和 BSP ADC 访问硬件。
 *          模块只管理一个内部静态实例，不提供注册接口或多实例能力。
 ******************************************************************************
 */

#ifndef GS08RA_H
#define GS08RA_H

#include <stdint.h>

#include "bsp_adc.h"
#include "bsp_gpio.h"

#define GS08RA_CHANNEL_COUNT 8U           /**< GS08RA 固定通道数量 */
#define GS08RA_ADC_FULL_SCALE_12BIT 4095U /**< 12 位 ADC 满量程值，反相计算结果范围为 0..4095 */

/**
 * @brief GS08RA module 返回状态
 */
typedef enum
{
    GS08RA_STATUS_OK = 0U,         /**< 操作成功 */
    GS08RA_STATUS_NULL = 1U,       /**< 配置或输出指针为空 */
    GS08RA_STATUS_INVALID = 2U,    /**< ADC 不是 12 位或均值采样次数配置非法 */
    GS08RA_STATUS_NOT_INIT = 3U,   /**< 唯一 GS08RA 实例尚未初始化 */
    GS08RA_STATUS_GPIO_ERROR = 4U, /**< GPIO BSP 初始化或写入失败 */
    GS08RA_STATUS_ADC_ERROR = 5U   /**< ADC BSP 初始化或读取失败 */
} GS08RA_Status_e;

/**
 * @brief GS08RA 唯一实例初始化配置单
 */
typedef struct
{
    BSP_GPIO_Init_Config_s s0_config; /**< S0 选择线 GPIO 配置，bit0，必须配置为普通输出 */
    BSP_GPIO_Init_Config_s s1_config; /**< S1 选择线 GPIO 配置，bit1，必须配置为普通输出 */
    BSP_GPIO_Init_Config_s s2_config; /**< S2 选择线 GPIO 配置，bit2，必须配置为普通输出 */
    BSP_ADC_Init_Config_s adc_config; /**< OUT 模拟输出 ADC 配置，当前板上测试使用 12 位 ADC */
    uint8_t mean_count;               /**< 每个通道的均值采样次数，范围 1..255 */
} GS08RA_Init_Config_s;

/**
 * @brief  初始化唯一 GS08RA 实例
 * @param  config GS08RA 初始化配置单，只读且仅在调用期间访问
 * @retval GS08RA_STATUS_OK 表示成功，其他值表示参数或 BSP 初始化错误
 * @note   本函数不注册或返回实例；重复调用会重新初始化唯一内部实例。
 *         任意初始化失败都会使实例保持未初始化状态。
 */
uint8_t GS08RA_Init(const GS08RA_Init_Config_s* config);

/**
 * @brief  扫描并读取 GS08RA 的全部八个通道
 * @param  values 八通道输出数组，调用者至少提供 GS08RA_CHANNEL_COUNT 个 uint16_t 元素
 * @retval GS08RA_STATUS_OK 表示成功，其他值表示实例状态或 BSP 访问错误
 * @note   输出按通道 0..7 排列，每路结果为 4095 减去 ADC 均值，范围为 0..4095；
 *         每次切换模拟选择器后先丢弃一次 ADC 转换，再完成配置次数的均值采样；
 *         本函数同步阻塞完成八路扫描，ADC 必须按 12 位配置初始化；
 *         唯一静态实例不支持多任务或中断并发调用。
 */
uint8_t GS08RA_Scan_Read(uint16_t values[GS08RA_CHANNEL_COUNT]);

#endif /* GS08RA_H */
