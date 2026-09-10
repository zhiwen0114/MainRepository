/**
 ******************************************************************************
 * @file    bsp_spi.h
 * @author  Xun Wei
 * @brief   SPI 板级多实例接口声明
 * @note    本文件属于 bsp 层，提供四线、主机模式、MSB 优先的阻塞式 SPI 事务。
 *          相同 SCK/MOSI/MISO 引脚组的实例自动共享总线，不同 CS、模式和速率彼此独立。
 ******************************************************************************
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdint.h>

#include "bsp_gpio.h"
#include "zf_driver_spi.h"

#define BSP_SPI_MAX_DEVICE_PER_BUS 4U     /**< 每个硬件 SPI 控制器最多注册的设备数 */
#define BSP_SPI_MAX_BAUDRATE_HZ 40000000U /**< SPI 最大配置速率，单位 Hz，为 80 MHz 总线时钟的一半 */

/**
 * @brief SPI BSP 返回状态
 */
typedef enum
{
    BSP_SPI_STATUS_OK = 0U,           /**< 操作成功 */
    BSP_SPI_STATUS_NULL = 1U,         /**< 实例、配置或发送缓冲区指针为空 */
    BSP_SPI_STATUS_INVALID = 2U,      /**< 引脚、模式、速率或传输长度非法 */
    BSP_SPI_STATUS_NOT_INIT = 3U,     /**< SPI 设备实例尚未初始化 */
    BSP_SPI_STATUS_ALREADY_INIT = 4U, /**< 同一个 SPI 设备实例被重复注册 */
    BSP_SPI_STATUS_BUS_CONFLICT = 5U, /**< 同一硬件 SPI 控制器已绑定另一组通信引脚 */
    BSP_SPI_STATUS_CS_CONFLICT = 6U,  /**< 同一共享总线上已经注册相同 CS 引脚 */
    BSP_SPI_STATUS_BUS_FULL = 7U,     /**< 当前共享总线的静态设备登记表已满 */
    BSP_SPI_STATUS_NO_MEMORY = 8U,    /**< FreeRTOS 无法为新总线创建互斥量 */
    BSP_SPI_STATUS_GPIO_ERROR = 9U,   /**< CS GPIO 初始化或电平控制失败 */
    BSP_SPI_STATUS_LOCK_ERROR = 10U   /**< 共享总线互斥量获取或释放失败 */
} BSP_SPI_Status_e;

/**
 * @brief SPI 时钟极性与相位模式
 */
typedef enum
{
    BSP_SPI_MODE_0 = 0U, /**< CPOL=0，CPHA=0 */
    BSP_SPI_MODE_1 = 1U, /**< CPOL=0，CPHA=1 */
    BSP_SPI_MODE_2 = 2U, /**< CPOL=1，CPHA=0 */
    BSP_SPI_MODE_3 = 3U  /**< CPOL=1，CPHA=1 */
} BSP_SPI_Mode_e;

/**
 * @brief SPI 设备初始化配置单
 */
typedef struct
{
    spi_sck_pin_enum sck_pin;   /**< SPI 时钟引脚，必须与 MOSI、MISO 属于同一硬件 SPI 控制器 */
    spi_mosi_pin_enum mosi_pin; /**< SPI 主机输出引脚，生命周期由板级引脚复用固定 */
    spi_miso_pin_enum miso_pin; /**< SPI 主机输入引脚，当前阶段不允许使用 SPI_MISO_NULL */
    gpio_pin_enum cs_pin;       /**< 设备独占的低有效普通 GPIO 片选引脚 */
    BSP_SPI_Mode_e mode;        /**< 设备 SPI 模式，范围 BSP_SPI_MODE_0..BSP_SPI_MODE_3 */
    uint32_t baudrate_hz;       /**< 设备通信速率，单位 Hz，范围 1..BSP_SPI_MAX_BAUDRATE_HZ */
} BSP_SPI_Init_Config_s;

/**
 * @brief SPI 设备运行实例
 * @note  实例存储空间由调用者持有，注册后必须在全部 SPI 访问结束前保持有效。
 */
typedef struct
{
    spi_sck_pin_enum sck_pin;   /**< 已注册的 SPI 时钟引脚 */
    spi_mosi_pin_enum mosi_pin; /**< 已注册的 SPI 主机输出引脚 */
    spi_miso_pin_enum miso_pin; /**< 已注册的 SPI 主机输入引脚 */
    BSP_GPIOInstance cs_gpio;   /**< 由本实例持有的低有效 CS GPIO 运行实例 */
    BSP_SPI_Mode_e mode;        /**< 当前设备要求的 SPI 模式 */
    uint32_t baudrate_hz;       /**< 当前设备要求的 SPI 速率，单位 Hz */
    uint8_t bus_index;          /**< 底层硬件 SPI 控制器编号，范围 0..SPI_NUM-1 */
    uint8_t is_initialized;     /**< 0 表示未注册，非 0 表示已经注册 */
} BSP_SPIInstance;

/**
 * @brief  注册一个 SPI 设备实例
 * @param  instance SPI 设备运行实例指针，调用者提供并长期持有存储空间
 * @param  config SPI 设备初始化配置单，只在调用期间读取
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示配置、资源或总线冲突错误
 * @note   应在调度器启动前完成全部设备注册。相同硬件控制器只有通信引脚完全一致时才允许共享，
 *         同一共享总线的 CS 必须不同；首次注册会动态创建一个 FreeRTOS 互斥量。
 */
uint8_t BSP_SPI_Register(BSP_SPIInstance* instance, const BSP_SPI_Init_Config_s* config);

/**
 * @brief  执行一次 8 位全双工 SPI 事务
 * @param  instance 已注册的 SPI 设备运行实例指针
 * @param  write_buffer 发送缓冲区，不允许为空，生命周期至少覆盖本次阻塞调用
 * @param  read_buffer 接收缓冲区，允许为空；非空时长度至少为 length 字节
 * @param  length 传输长度，单位 byte，必须大于 0
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示参数、状态、GPIO 或互斥错误
 * @note   本函数在整个缓冲区传输期间保持当前实例 CS 为低，并自动应用实例模式和速率；
 *         禁止在中断上下文调用，任务中调用时会阻塞等待同一共享总线空闲。
 */
uint8_t BSP_SPI_Transfer_8Bit(
    BSP_SPIInstance* instance,
    const uint8_t* write_buffer,
    uint8_t* read_buffer,
    uint32_t length);

/**
 * @brief  执行一次 16 位全双工 SPI 事务
 * @param  instance 已注册的 SPI 设备运行实例指针
 * @param  write_buffer 发送缓冲区，不允许为空，生命周期至少覆盖本次阻塞调用
 * @param  read_buffer 接收缓冲区，允许为空；非空时长度至少为 length 个 uint16_t
 * @param  length 传输长度，单位 uint16_t，必须大于 0
 * @retval BSP_SPI_STATUS_OK 表示成功，其他值表示参数、状态、GPIO 或互斥错误
 * @note   每个 16 位数据按高字节在前发送；事务期间 CS 保持为低。禁止在中断上下文调用。
 */
uint8_t BSP_SPI_Transfer_16Bit(
    BSP_SPIInstance* instance,
    const uint16_t* write_buffer,
    uint16_t* read_buffer,
    uint32_t length);

#endif /* BSP_SPI_H */
