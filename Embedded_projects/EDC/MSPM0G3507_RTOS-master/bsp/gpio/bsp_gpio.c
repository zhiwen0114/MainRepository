/**
******************************************************************************
* @file    bsp_gpio.c
* @author  Xun Wei
* @brief   GPIO 板级接口实现
* @note    当前实现通过逐飞 GPIO 驱动提供普通输出初始化和电平写入能力。
******************************************************************************
*/

#include "bsp_gpio.h"

#include <stddef.h>

/**
 * @brief  检查 GPIO 输出初始化配置是否合法
 * @param  config GPIO BSP 初始化配置单
 * @retval 0 表示配置非法，非 0 表示配置合法
 */
static uint8_t BSP_GPIO_Is_Config_Valid(const BSP_GPIO_Init_Config_s* config)
{
    if (config == NULL)
    {
        return 0U;
    }

    if (config->pin >= GPIO_MAX)
    {
        return 0U;
    }

    if (config->direction != GPO)
    {
        return 0U;
    }

    if ((config->mode != GPO_PUSH_PULL) && (config->mode != GPO_OPEN_DTAIN))
    {
        return 0U;
    }

    if (config->initial_level > GPIO_HIGH)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief  初始化一个 GPIO BSP 实例
 * @param  instance GPIO BSP 运行实例指针；存储空间由调用者持有且必须长期有效
 * @param  config GPIO BSP 初始化配置单，只读且仅在调用期间访问
 * @retval BSP_GPIO_STATUS_OK 表示成功，其他值表示参数或状态错误
 * @note   当前阶段只支持普通 GPIO 输出，初始化过程为同步阻塞调用。
 */
uint8_t BSP_GPIO_Register(BSP_GPIOInstance* instance, const BSP_GPIO_Init_Config_s* config)
{
    if ((instance == NULL) || (config == NULL))
    {
        return BSP_GPIO_STATUS_NULL;
    }

    if (BSP_GPIO_Is_Config_Valid(config) == 0U)
    {
        return BSP_GPIO_STATUS_INVALID;
    }

    instance->pin = config->pin;
    instance->direction = config->direction;
    instance->mode = config->mode;
    instance->current_level = config->initial_level;
    instance->is_initialized = 0U;

    gpio_init(instance->pin, instance->direction, instance->current_level, instance->mode);
    instance->is_initialized = 1U;

    return BSP_GPIO_STATUS_OK;
}

/**
 * @brief  写入 GPIO 输出电平
 * @param  instance 已初始化的 GPIO BSP 运行实例指针
 * @param  level 目标电平：0 为低电平，1 为高电平
 * @retval BSP_GPIO_STATUS_OK 表示成功，其他值表示参数或状态错误
 * @note   本函数仅操作由 BSP_GPIO_Register() 初始化的输出实例。
 */
uint8_t BSP_GPIO_Write(BSP_GPIOInstance* instance, uint8_t level)
{
    if (instance == NULL)
    {
        return BSP_GPIO_STATUS_NULL;
    }

    if (instance->is_initialized == 0U)
    {
        return BSP_GPIO_STATUS_NOT_INIT;
    }

    if (level > GPIO_HIGH)
    {
        return BSP_GPIO_STATUS_INVALID;
    }

    gpio_set_level(instance->pin, level);
    instance->current_level = level;

    return BSP_GPIO_STATUS_OK;
}
