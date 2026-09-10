/**
 ******************************************************************************
 * @file    bsp_adc.c
 * @author  Xun Wei
 * @brief   ADC 板级接口实现
 * @note    当前实现使用 SeekFree ADC 驱动完成阻塞式单次采样和均值采样。
 *          本文件不包含 GPIO 选择线或具体传感器逻辑。
 ******************************************************************************
 */

#include "bsp_adc.h"

#include <stddef.h>

/**
 * @brief  获取 ADC 引脚枚举中的 ADC 外设编号
 * @param  adc_pin ADC 输入引脚枚举
 * @retval ADC 外设编号
 */
static uint8_t BSP_ADC_Get_ADC_Index(adc_pin_enum adc_pin)
{
    return (uint8_t)(((uint32_t)adc_pin >> ADC_INDEX_OFFSET) & ADC_INDEX_MASK);
}

/**
 * @brief  获取 ADC 引脚枚举中的 ADC 通道编号
 * @param  adc_pin ADC 输入引脚枚举
 * @retval ADC 通道编号
 */
static uint8_t BSP_ADC_Get_ADC_Channel(adc_pin_enum adc_pin)
{
    return (uint8_t)(((uint32_t)adc_pin >> ADC_CHANNEL_OFFSET) & ADC_CHANNEL_MASK);
}

/**
 * @brief  判断 ADC BSP 初始化配置是否合法
 * @param  config ADC BSP 初始化配置单
 * @retval 1 表示合法，0 表示非法
 */
static uint8_t BSP_ADC_Is_Config_Valid(const BSP_ADC_Init_Config_s* config)
{
    if (config == NULL)
    {
        return 0U;
    }

    if (BSP_ADC_Get_ADC_Index(config->adc_pin) >= ADC_NUM)
    {
        return 0U;
    }

    if (BSP_ADC_Get_ADC_Channel(config->adc_pin) > ADC_CHANNEL_7)
    {
        return 0U;
    }

    if (config->resolution > ADC_8BIT)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief  初始化一个 ADC BSP 实例
 * @param  instance ADC BSP 运行实例指针，调用者提供存储空间，BSP 不拥有该对象
 * @param  config ADC BSP 初始化配置单
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数会调用底层 adc_init() 配置指定 ADC 输入引脚和分辨率。
 */
uint8_t BSP_ADC_Register(BSP_ADCInstance* instance, const BSP_ADC_Init_Config_s* config)
{
    if ((instance == NULL) || (config == NULL))
    {
        return BSP_ADC_STATUS_NULL;
    }

    if (BSP_ADC_Is_Config_Valid(config) == 0U)
    {
        return BSP_ADC_STATUS_INVALID;
    }

    instance->adc_pin = config->adc_pin;
    instance->resolution = config->resolution;
    instance->is_initialized = 0U;

    adc_init(instance->adc_pin, instance->resolution);
    instance->is_initialized = 1U;

    return BSP_ADC_STATUS_OK;
}

/**
 * @brief  读取一次 ADC 转换结果
 * @param  instance ADC BSP 运行实例指针
 * @param  value ADC 转换结果输出指针，12 位分辨率下范围为 0..4095
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数为阻塞式单次采样，底层转换完成后返回。
 */
uint8_t BSP_ADC_Read(BSP_ADCInstance* instance, uint16_t* value)
{
    if ((instance == NULL) || (value == NULL))
    {
        return BSP_ADC_STATUS_NULL;
    }

    if (instance->is_initialized == 0U)
    {
        return BSP_ADC_STATUS_NOT_INIT;
    }

    *value = adc_convert(instance->adc_pin);

    return BSP_ADC_STATUS_OK;
}

/**
 * @brief  读取 ADC 均值滤波结果
 * @param  instance ADC BSP 运行实例指针
 * @param  count 均值滤波采样次数，范围 1..255
 * @param  value ADC 均值结果输出指针，12 位分辨率下范围为 0..4095
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数会连续阻塞采样 count 次，调试期验收默认使用 5 次均值。
 */
uint8_t BSP_ADC_Read_Mean(BSP_ADCInstance* instance, uint8_t count, uint16_t* value)
{
    if ((instance == NULL) || (value == NULL))
    {
        return BSP_ADC_STATUS_NULL;
    }

    if (instance->is_initialized == 0U)
    {
        return BSP_ADC_STATUS_NOT_INIT;
    }

    if (count == 0U)
    {
        return BSP_ADC_STATUS_INVALID;
    }

    *value = adc_mean_filter_convert(instance->adc_pin, count);

    return BSP_ADC_STATUS_OK;
}
