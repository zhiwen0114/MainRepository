/**
 ******************************************************************************
 * @file    bsp_gpio.h
 * @author  Xun Wei
 * @brief   GPIO 板级接口声明
 * @note    本文件属于 bsp 层，仅封装 GPIO 输出初始化和电平写入能力。
 *          上层不得绕过本接口直接调用具体芯片或逐飞 GPIO 驱动。
 ******************************************************************************
 */

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdint.h>

#include "zf_driver_gpio.h"

/**
 * @brief GPIO BSP 返回状态
 */
typedef enum
{
    BSP_GPIO_STATUS_OK = 0U,      /**< 操作成功 */
    BSP_GPIO_STATUS_NULL = 1U,    /**< 实例或配置指针为空 */
    BSP_GPIO_STATUS_INVALID = 2U, /**< 引脚、方向、模式或电平配置非法 */
    BSP_GPIO_STATUS_NOT_INIT = 3U /**< GPIO 实例尚未初始化 */
} BSP_GPIO_Status_e;

/**
 * @brief GPIO BSP 初始化配置单
 */
typedef struct
{
    gpio_pin_enum pin;       /**< GPIO 引脚枚举，生命周期由底层硬件固定 */
    gpio_dir_enum direction; /**< GPIO 方向；当前阶段仅支持 GPO 输出 */
    uint8_t initial_level;   /**< 初始输出电平：0 为低电平，1 为高电平 */
    gpio_mode_enum mode;     /**< GPIO 模式；当前阶段仅支持推挽或开漏输出 */
} BSP_GPIO_Init_Config_s;

/**
 * @brief GPIO BSP 运行实例
 */
typedef struct
{
    gpio_pin_enum pin;       /**< 已初始化的 GPIO 引脚 */
    gpio_dir_enum direction; /**< GPIO 方向；当前阶段固定为 GPO */
    gpio_mode_enum mode;     /**< GPIO 输出模式 */
    uint8_t current_level;   /**< 最近一次写入电平：0 为低电平，1 为高电平 */
    uint8_t is_initialized;  /**< 0 表示未初始化，非 0 表示已经初始化 */
} BSP_GPIOInstance;

/**
 * @brief  初始化一个 GPIO BSP 实例
 * @param  instance GPIO BSP 运行实例指针；存储空间由调用者持有且必须长期有效
 * @param  config GPIO BSP 初始化配置单，只读且仅在调用期间访问
 * @retval BSP_GPIO_STATUS_OK 表示成功，其他值表示参数或状态错误
 * @note   当前阶段只支持普通 GPIO 输出，初始化过程为同步阻塞调用。
 */
uint8_t BSP_GPIO_Register(BSP_GPIOInstance* instance, const BSP_GPIO_Init_Config_s* config);

/**
 * @brief  写入 GPIO 输出电平
 * @param  instance 已初始化的 GPIO BSP 运行实例指针
 * @param  level 目标电平：0 为低电平，1 为高电平
 * @retval BSP_GPIO_STATUS_OK 表示成功，其他值表示参数或状态错误
 * @note   本函数仅操作由 BSP_GPIO_Register() 初始化的输出实例。
 */
uint8_t BSP_GPIO_Write(BSP_GPIOInstance* instance, uint8_t level);

#endif /* BSP_GPIO_H */
