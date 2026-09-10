/**
 ******************************************************************************
 * @file    icm45686.h
 * @author  Xun Wei
 * @brief   ICM45686 轮询驱动结构体与接口声明
 * @note    本文件属于 module 层，通过通用 SPI BSP 访问 ICM45686，不包含具体 MCU 引脚。
 *          当前仅支持寄存器轮询，禁止在中断上下文调用公开方法。
 ******************************************************************************
 */

#ifndef ICM45686_H
#define ICM45686_H

#include <stdint.h>

#include "bsp_spi.h"
#include "icm45686reg.h"

/**
 * @brief ICM45686 驱动状态
 */
typedef enum
{
    ICM45686_STATUS_OK = 0U,                /**< 操作成功 */
    ICM45686_STATUS_NULL = 1U,              /**< 实例、配置或输出指针为空 */
    ICM45686_STATUS_INVALID_CONFIG = 2U,    /**< 量程、ODR 或 SPI 实例配置非法 */
    ICM45686_STATUS_SPI_ERROR = 3U,         /**< 底层 SPI 事务失败 */
    ICM45686_STATUS_RESET_TIMEOUT = 4U,     /**< 软复位位未在规定时间内清零 */
    ICM45686_STATUS_WHO_AM_I_MISMATCH = 5U, /**< WHO_AM_I 不是 0xE9 */
    ICM45686_STATUS_VERIFY_ERROR = 6U,      /**< 初始化寄存器回读值与期望不一致 */
    ICM45686_STATUS_NOT_INIT = 7U,          /**< 实例尚未成功初始化 */
    ICM45686_STATUS_ALREADY_INIT = 8U,      /**< 同一运行实例被重复初始化 */
    ICM45686_STATUS_NO_DATA = 9U            /**< 尚未成功取得任何轮询样本 */
} ICM45686_Status_e;

/**
 * @brief ICM45686 加速度满量程选择
 */
typedef enum
{
    ICM45686_ACCEL_FSR_32G = 0U, /**< 满量程为 ±32g */
    ICM45686_ACCEL_FSR_16G = 1U, /**< 满量程为 ±16g */
    ICM45686_ACCEL_FSR_8G = 2U,  /**< 满量程为 ±8g */
    ICM45686_ACCEL_FSR_4G = 3U,  /**< 满量程为 ±4g */
    ICM45686_ACCEL_FSR_2G = 4U   /**< 满量程为 ±2g */
} ICM45686_Accel_FSR_e;

/**
 * @brief ICM45686 陀螺仪满量程选择
 */
typedef enum
{
    ICM45686_GYRO_FSR_4000DPS = 0U,  /**< 满量程为 ±4000deg/s */
    ICM45686_GYRO_FSR_2000DPS = 1U,  /**< 满量程为 ±2000deg/s */
    ICM45686_GYRO_FSR_1000DPS = 2U,  /**< 满量程为 ±1000deg/s */
    ICM45686_GYRO_FSR_500DPS = 3U,   /**< 满量程为 ±500deg/s */
    ICM45686_GYRO_FSR_250DPS = 4U,   /**< 满量程为 ±250deg/s */
    ICM45686_GYRO_FSR_125DPS = 5U,   /**< 满量程为 ±125deg/s */
    ICM45686_GYRO_FSR_62_5DPS = 6U,  /**< 满量程为 ±62.5deg/s */
    ICM45686_GYRO_FSR_31_25DPS = 7U, /**< 满量程为 ±31.25deg/s */
    ICM45686_GYRO_FSR_15_625DPS = 8U /**< 满量程为 ±15.625deg/s */
} ICM45686_Gyro_FSR_e;

/**
 * @brief ICM45686 低噪声模式输出数据率选择
 */
typedef enum
{
    ICM45686_ODR_6400HZ = 0x03U, /**< 输出数据率 6400Hz */
    ICM45686_ODR_3200HZ = 0x04U, /**< 输出数据率 3200Hz */
    ICM45686_ODR_1600HZ = 0x05U, /**< 输出数据率 1600Hz */
    ICM45686_ODR_800HZ = 0x06U,  /**< 输出数据率 800Hz */
    ICM45686_ODR_400HZ = 0x07U,  /**< 输出数据率 400Hz */
    ICM45686_ODR_200HZ = 0x08U,  /**< 输出数据率 200Hz */
    ICM45686_ODR_100HZ = 0x09U,  /**< 输出数据率 100Hz */
    ICM45686_ODR_50HZ = 0x0AU,   /**< 输出数据率 50Hz */
    ICM45686_ODR_25HZ = 0x0BU,   /**< 输出数据率 25Hz */
    ICM45686_ODR_12_5HZ = 0x0CU  /**< 输出数据率 12.5Hz */
} ICM45686_ODR_e;

/**
 * @brief ICM45686 初始化配置单
 */
typedef struct
{
    BSP_SPIInstance* spi_instance;  /**< 已注册的 SPI BSP 实例；由调用者持有且须覆盖本实例全生命周期，不可为空 */
    ICM45686_Accel_FSR_e accel_fsr; /**< 加速度满量程 */
    ICM45686_Gyro_FSR_e gyro_fsr;   /**< 陀螺仪满量程 */
    ICM45686_ODR_e odr;             /**< 加速度计与陀螺仪共同使用的低噪声模式 ODR */
} ICM45686_Init_Config_s;

/**
 * @brief ICM45686 六轴与温度数据
 */
typedef struct
{
    int16_t accel_raw[3];    /**< 三轴加速度原始值，顺序 X/Y/Z，16 位二进制补码 */
    int16_t gyro_raw[3];     /**< 三轴角速度原始值，顺序 X/Y/Z，16 位二进制补码 */
    int16_t temperature_raw; /**< 温度原始值，16 位二进制补码 */
    float accel_g[3];        /**< 三轴加速度，单位 g，顺序 X/Y/Z */
    float gyro_dps[3];       /**< 三轴角速度，单位 deg/s，顺序 X/Y/Z */
    float temperature_c;     /**< 芯片温度，单位 degC */
    uint32_t sample_count;   /**< 成功轮询取得的样本累计数 */
} ICM45686_Data_s;

/**
 * @brief ICM45686 调试期初始化与通信诊断信息
 * @note  调试期结构体：用于当前 Module 板上验收，验收后应收敛为正式错误统计或删除寄存器快照。
 */
typedef struct
{
    uint32_t communication_error_count;                        /**< 调试期成员：底层 SPI 事务失败累计次数 */
    uint8_t who_am_i;                                          /**< 调试期成员：WHO_AM_I 回读值 */
    uint8_t accel_config0;                                     /**< 调试期成员：ACCEL_CONFIG0 回读值 */
    uint8_t gyro_config0;                                      /**< 调试期成员：GYRO_CONFIG0 回读值 */
    uint8_t pwr_mgmt0;                                         /**< 调试期成员：PWR_MGMT0 回读值 */
    uint8_t sreg_ctrl;                                         /**< 调试期成员：SREG_CTRL 回读值 */
    uint8_t first_error_register;                              /**< 调试期成员：首次初始化错误对应的寄存器地址 */
    uint8_t first_error_expected;                              /**< 调试期成员：首次初始化错误的期望值 */
    uint8_t first_error_actual;                                /**< 调试期成员：首次初始化错误的实际值 */
    uint8_t last_spi_status;                                   /**< 调试期成员：最近一次底层 SPI 状态 */
    uint8_t last_raw_frame[ICM45686_SENSOR_DATA_FRAME_LENGTH]; /**< 调试期成员：最近一次成功读取的 14 字节原始帧 */
} ICM45686_Diagnostics_s;

/**
 * @brief ICM45686 运行实例
 * @note  实例存储空间由调用者持有，初始化后必须在全部访问结束前保持有效；外部应通过公开方法访问数据。
 */
typedef struct
{
    BSP_SPIInstance* spi_instance;      /**< 关联 SPI BSP 实例，所有权仍属于调用者 */
    ICM45686_Data_s data;               /**< 最近一次成功轮询得到的数据 */
    ICM45686_Diagnostics_s diagnostics; /**< 调试期成员：初始化与通信诊断快照 */
    float accel_lsb_per_g;              /**< 当前加速度灵敏度，单位 LSB/g */
    float gyro_lsb_per_dps;             /**< 当前陀螺仪灵敏度，单位 LSB/(deg/s) */
    uint8_t is_initialized;             /**< 0 表示未成功初始化，非 0 表示可执行轮询更新 */
} ICM45686Instance;

/**
 * @brief  初始化一个 ICM45686 运行实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval ICM45686_STATUS_OK 表示软复位、身份校验、配置和回读全部成功，其他值表示对应失败原因
 * @note   本函数包含约 1~10ms 复位等待及 50ms 六轴启动等待，禁止在中断上下文调用。
 */
uint8_t ICM45686_Register(ICM45686Instance* instance, const ICM45686_Init_Config_s* config);

/**
 * @brief  轮询读取一次 ICM45686 六轴与温度寄存器
 * @param  instance 已成功初始化的运行实例，不允许为空
 * @retval ICM45686_STATUS_OK 表示数据读取和转换成功，其他值表示实例状态或 SPI 错误
 * @note   本函数执行一次 15 字节阻塞 SPI 事务，禁止在中断上下文调用。
 */
uint8_t ICM45686_Update(ICM45686Instance* instance);

/**
 * @brief  获取最近一次成功轮询得到的数据
 * @param  instance 已成功初始化的运行实例，不允许为空
 * @param  data 输出数据，由调用者持有，不允许为空
 * @retval ICM45686_STATUS_OK 表示已复制有效数据，ICM45686_STATUS_NO_DATA 表示尚无样本，其他值表示参数或状态错误
 */
uint8_t ICM45686_Get_Data(const ICM45686Instance* instance, ICM45686_Data_s* data);

/**
 * @brief  获取 ICM45686 初始化与通信诊断快照
 * @param  instance ICM45686 运行实例，不允许为空；初始化失败时仍可读取
 * @param  diagnostics 输出诊断结构体，由调用者持有，不允许为空
 * @note   调试期接口：用于 Module 板上验收，验证完成后应删除或收敛为内部诊断。
 */
void ICM45686_Get_Diagnostics(const ICM45686Instance* instance, ICM45686_Diagnostics_s* diagnostics);

#endif /* ICM45686_H */
