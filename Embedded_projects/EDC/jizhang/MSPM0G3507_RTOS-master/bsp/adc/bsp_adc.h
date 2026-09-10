/**
 ******************************************************************************
 * @file    bsp_adc.h
 * @author  Xun Wei
 * @brief   ADC 板级接口声明
 * @note    本文件属于 bsp 层，仅封装 ADC 外设初始化与采样能力。
 *          module 和 application 应通过本接口访问 ADC，不直接调用底层驱动。
 ******************************************************************************
 */

#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

#include "zf_driver_adc.h"

#define BSP_ADC_RESOLUTION_12BIT ADC_12BIT /**< BSP 公共 12 位 ADC 分辨率定义，屏蔽上层对底层枚举名称的直接依赖 */

/**
 * @brief ADC BSP 返回状态
 */
typedef enum
{
    BSP_ADC_STATUS_OK = 0U,      /**< 操作成功 */
    BSP_ADC_STATUS_NULL = 1U,    /**< 指针参数为空 */
    BSP_ADC_STATUS_INVALID = 2U, /**< 配置参数非法 */
    BSP_ADC_STATUS_NOT_INIT = 3U /**< ADC 实例尚未初始化 */
} BSP_ADC_Status_e;

/**
 * @brief ADC BSP 初始化配置单
 */
typedef struct
{
    adc_pin_enum adc_pin;           /**< ADC 输入引脚与通道枚举，包含 ADC 实例、通道和 GPIO 引脚信息 */
    adc_resolution_enum resolution; /**< ADC 分辨率，取值见 adc_resolution_enum，12 位范围为 0..4095 */
} BSP_ADC_Init_Config_s;

/**
 * @brief ADC BSP 运行实例
 */
typedef struct
{
    adc_pin_enum adc_pin;           /**< ADC 输入引脚与通道枚举 */
    adc_resolution_enum resolution; /**< ADC 分辨率，12 位范围为 0..4095 */
    uint8_t is_initialized;         /**< 1 表示已初始化，0 表示未初始化 */
} BSP_ADCInstance;

/**
 * @brief  初始化一个 ADC BSP 实例
 * @param  instance ADC BSP 运行实例指针，调用者提供存储空间，BSP 不拥有该对象
 * @param  config ADC BSP 初始化配置单
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数会调用底层 adc_init() 配置指定 ADC 输入引脚和分辨率。
 */
uint8_t BSP_ADC_Register(BSP_ADCInstance* instance, const BSP_ADC_Init_Config_s* config);

/**
 * @brief  读取一次 ADC 转换结果
 * @param  instance ADC BSP 运行实例指针
 * @param  value ADC 转换结果输出指针，12 位分辨率下范围为 0..4095
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数为阻塞式单次采样，底层转换完成后返回。
 */
uint8_t BSP_ADC_Read(BSP_ADCInstance* instance, uint16_t* value);

/**
 * @brief  读取 ADC 均值滤波结果
 * @param  instance ADC BSP 运行实例指针
 * @param  count 均值滤波采样次数，范围 1..255
 * @param  value ADC 均值结果输出指针，12 位分辨率下范围为 0..4095
 * @retval BSP_ADC_STATUS_OK 表示成功，其他值表示错误
 * @note   本函数会连续阻塞采样 count 次，调试期验收默认使用 5 次均值。
 */
uint8_t BSP_ADC_Read_Mean(BSP_ADCInstance* instance, uint8_t count, uint16_t* value);

#endif /* BSP_ADC_H */
