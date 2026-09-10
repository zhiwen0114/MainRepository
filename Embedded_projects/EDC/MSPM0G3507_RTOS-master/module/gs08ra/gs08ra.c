/**
 ******************************************************************************
 * @file    gs08ra.c
 * @author  Xun Wei
 * @brief   GS08RA 八路灰度传感器实现
 * @note    本文件属于 module 层，仅通过 BSP 接口操作三根选择线和 ADC。
 ******************************************************************************
 */

#include "gs08ra.h"

#include <stddef.h>
#include <string.h>

/**
 * @brief GS08RA 唯一运行实例
 */
typedef struct
{
    BSP_GPIOInstance s0_instance; /**< S0 选择线 BSP GPIO 运行实例 */
    BSP_GPIOInstance s1_instance; /**< S1 选择线 BSP GPIO 运行实例 */
    BSP_GPIOInstance s2_instance; /**< S2 选择线 BSP GPIO 运行实例 */
    BSP_ADCInstance adc_instance; /**< OUT 模拟输出 BSP ADC 运行实例 */
    uint8_t mean_count;           /**< 每通道均值采样次数，范围 1..255 */
    uint8_t is_initialized;       /**< 0 表示未初始化，非 0 表示唯一实例已经初始化 */
} GS08RAInstance;

static GS08RAInstance gs08ra_instance = {0}; /**< GS08RA 唯一私有运行实例 */

/**
 * @brief  设置 GS08RA 模拟选择器通道
 * @param  instance GS08RA 唯一运行实例指针，不允许为空
 * @param  channel 目标通道，范围 0..7
 * @retval GS08RA_STATUS_OK 表示成功，其他值表示通道非法或 GPIO BSP 写入失败
 */
static uint8_t GS08RA_Set_Channel(GS08RAInstance* instance, uint8_t channel)
{
    if (channel >= GS08RA_CHANNEL_COUNT)
    {
        return GS08RA_STATUS_INVALID;
    }

    if (BSP_GPIO_Write(&instance->s0_instance, (uint8_t)(channel & 0x01U)) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    if (BSP_GPIO_Write(&instance->s1_instance, (uint8_t)((channel >> 1U) & 0x01U)) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    if (BSP_GPIO_Write(&instance->s2_instance, (uint8_t)((channel >> 2U) & 0x01U)) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    return GS08RA_STATUS_OK;
}

/**
 * @brief  初始化唯一 GS08RA 实例
 * @param  config GS08RA 初始化配置单，只读且仅在调用期间访问
 * @retval GS08RA_STATUS_OK 表示成功，其他值表示参数或 BSP 初始化错误
 * @note   本函数不注册或返回实例；重复调用会重新初始化唯一内部实例。
 *         任意初始化失败都会使实例保持未初始化状态。
 */
uint8_t GS08RA_Init(const GS08RA_Init_Config_s* config)
{
    uint8_t status = GS08RA_STATUS_OK;

    gs08ra_instance.is_initialized = 0U;

    if (config == NULL)
    {
        return GS08RA_STATUS_NULL;
    }

    if ((config->adc_config.resolution != BSP_ADC_RESOLUTION_12BIT) || (config->mean_count == 0U))
    {
        return GS08RA_STATUS_INVALID;
    }

    if (BSP_GPIO_Register(&gs08ra_instance.s0_instance, &config->s0_config) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    if (BSP_GPIO_Register(&gs08ra_instance.s1_instance, &config->s1_config) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    if (BSP_GPIO_Register(&gs08ra_instance.s2_instance, &config->s2_config) != BSP_GPIO_STATUS_OK)
    {
        return GS08RA_STATUS_GPIO_ERROR;
    }

    if (BSP_ADC_Register(&gs08ra_instance.adc_instance, &config->adc_config) != BSP_ADC_STATUS_OK)
    {
        return GS08RA_STATUS_ADC_ERROR;
    }

    gs08ra_instance.mean_count = config->mean_count;

    status = GS08RA_Set_Channel(&gs08ra_instance, 0U);
    if (status != GS08RA_STATUS_OK)
    {
        return status;
    }

    gs08ra_instance.is_initialized = 1U;

    return GS08RA_STATUS_OK;
}

/**
 * @brief  扫描并读取 GS08RA 的全部八个通道
 * @param  values 八通道输出数组，调用者至少提供 GS08RA_CHANNEL_COUNT 个 uint16_t 元素
 * @retval GS08RA_STATUS_OK 表示成功，其他值表示实例状态或 BSP 访问错误
 * @note   输出按通道 0..7 排列，每路结果为 4095 减去 ADC 均值，范围为 0..4095；
 *         每次切换模拟选择器后先丢弃一次 ADC 转换，降低前一通道残留影响，
 *         再同步阻塞完成配置次数的均值采样；ADC 必须按 12 位配置初始化；
 *         唯一静态实例不支持多任务或中断并发调用。
 */
uint8_t GS08RA_Scan_Read(uint16_t values[GS08RA_CHANNEL_COUNT])
{
    uint16_t scan_values[GS08RA_CHANNEL_COUNT] = {0};
    uint8_t channel = 0U;

    if (values == NULL)
    {
        return GS08RA_STATUS_NULL;
    }

    if (gs08ra_instance.is_initialized == 0U)
    {
        return GS08RA_STATUS_NOT_INIT;
    }

    for (channel = 0U; channel < GS08RA_CHANNEL_COUNT; channel++)
    {
        uint16_t adc_value = 0U;
        uint16_t discarded_adc_value = 0U;
        uint8_t status = GS08RA_Set_Channel(&gs08ra_instance, channel);

        if (status != GS08RA_STATUS_OK)
        {
            return status;
        }

        if (BSP_ADC_Read(
                &gs08ra_instance.adc_instance,
                &discarded_adc_value)
            != BSP_ADC_STATUS_OK)
        {
            return GS08RA_STATUS_ADC_ERROR;
        }

        if (BSP_ADC_Read_Mean(
                &gs08ra_instance.adc_instance,
                gs08ra_instance.mean_count,
                &adc_value)
            != BSP_ADC_STATUS_OK)
        {
            return GS08RA_STATUS_ADC_ERROR;
        }

        if (adc_value > GS08RA_ADC_FULL_SCALE_12BIT)
        {
            return GS08RA_STATUS_ADC_ERROR;
        }

        scan_values[channel] = (uint16_t)(GS08RA_ADC_FULL_SCALE_12BIT - adc_value);
    }

    memcpy(values, scan_values, sizeof(scan_values));

    return GS08RA_STATUS_OK;
}
