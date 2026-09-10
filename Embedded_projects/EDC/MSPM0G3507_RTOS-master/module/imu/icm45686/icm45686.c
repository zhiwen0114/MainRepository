/**
 ******************************************************************************
 * @file    icm45686.c
 * @author  Xun Wei
 * @brief   ICM45686 轮询驱动实现
 * @note    本文件属于 module 层，当前只实现软复位、基础配置、寄存器回读和轮询数据转换。
 ******************************************************************************
 */

#include "icm45686.h"

#include <string.h>

#include "bsp_rtos.h"

#define ICM45686_RESET_POLL_COUNT 10U                                       /**< 软复位完成状态最大轮询次数 */
#define ICM45686_RESET_POLL_DELAY_MS 1U                                     /**< 软复位状态轮询间隔，单位 ms */
#define ICM45686_POWER_READY_DELAY_MS 1U                                    /**< 上电后首次寄存器访问前等待时间，单位 ms */
#define ICM45686_SENSOR_START_DELAY_MS 50U                                  /**< 六轴低噪声模式启动等待时间，覆盖 35ms 陀螺仪启动时间 */
#define ICM45686_IREG_WAIT_MS 1U                                            /**< 间接寄存器操作等待时间，覆盖数据手册规定的最小 4us */
#define ICM45686_SPI_BUFFER_LENGTH (ICM45686_SENSOR_DATA_FRAME_LENGTH + 1U) /**< 地址字节加最大数据帧长度 */

/**
 * @brief 记录首次初始化错误的寄存器上下文
 * @param instance ICM45686 运行实例，不允许为空
 * @param register_address 发生错误的寄存器地址
 * @param expected 期望值
 * @param actual 实际值
 */
static void ICM45686_Record_First_Error(
    ICM45686Instance* instance,
    uint8_t register_address,
    uint8_t expected,
    uint8_t actual)
{
    if (instance->diagnostics.first_error_register == 0U)
    {
        instance->diagnostics.first_error_register = register_address;
        instance->diagnostics.first_error_expected = expected;
        instance->diagnostics.first_error_actual = actual;
    }
}

/**
 * @brief 执行一次 ICM45686 寄存器读取
 * @param instance ICM45686 运行实例，不允许为空
 * @param register_address 起始寄存器地址
 * @param data 接收缓冲区，不允许为空
 * @param length 读取长度，单位 byte，范围 1..14
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示参数或 SPI 错误
 */
static uint8_t ICM45686_Read_Registers(
    ICM45686Instance* instance,
    uint8_t register_address,
    uint8_t* data,
    uint8_t length)
{
    uint8_t tx_buffer[ICM45686_SPI_BUFFER_LENGTH] = {0};
    uint8_t rx_buffer[ICM45686_SPI_BUFFER_LENGTH] = {0};
    uint8_t spi_status = BSP_SPI_STATUS_OK;

    if ((instance == NULL) || (data == NULL) || (length == 0U) || (length > ICM45686_SENSOR_DATA_FRAME_LENGTH))
    {
        return ICM45686_STATUS_NULL;
    }

    tx_buffer[0] = (uint8_t)(register_address | ICM45686_SPI_READ_FLAG);
    spi_status = BSP_SPI_Transfer_8Bit(
        instance->spi_instance,
        tx_buffer,
        rx_buffer,
        (uint32_t)length + 1U);
    instance->diagnostics.last_spi_status = spi_status;

    if (spi_status != BSP_SPI_STATUS_OK)
    {
        instance->diagnostics.communication_error_count++;
        return ICM45686_STATUS_SPI_ERROR;
    }

    (void)memcpy(data, &rx_buffer[1], length);
    return ICM45686_STATUS_OK;
}

/**
 * @brief 执行一次 ICM45686 单寄存器写入
 * @param instance ICM45686 运行实例，不允许为空
 * @param register_address 目标寄存器地址
 * @param value 写入值
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示参数或 SPI 错误
 */
static uint8_t ICM45686_Write_Register(
    ICM45686Instance* instance,
    uint8_t register_address,
    uint8_t value)
{
    const uint8_t tx_buffer[2] = {
        (uint8_t)(register_address & ICM45686_SPI_WRITE_ADDRESS_MASK),
        value};
    uint8_t spi_status = BSP_SPI_STATUS_OK;

    if (instance == NULL)
    {
        return ICM45686_STATUS_NULL;
    }

    spi_status = BSP_SPI_Transfer_8Bit(instance->spi_instance, tx_buffer, NULL, 2U);
    instance->diagnostics.last_spi_status = spi_status;

    if (spi_status != BSP_SPI_STATUS_OK)
    {
        instance->diagnostics.communication_error_count++;
        ICM45686_Record_First_Error(instance, register_address, value, 0U);
        return ICM45686_STATUS_SPI_ERROR;
    }

    return ICM45686_STATUS_OK;
}

/**
 * @brief 写入一个 ICM45686 间接寄存器
 * @param instance ICM45686 运行实例，不允许为空
 * @param internal_address 带内部空间基地址的 16 位间接寄存器地址
 * @param value 写入值
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示参数或 SPI 错误
 * @note  数据手册要求地址高字节、地址低字节和数据在同一个突发写事务中完成。
 */
static uint8_t ICM45686_Write_Indirect_Register(
    ICM45686Instance* instance,
    uint16_t internal_address,
    uint8_t value)
{
    const uint8_t tx_buffer[4] = {
        ICM45686_REG_IREG_ADDR_15_8,
        (uint8_t)(internal_address >> 8U),
        (uint8_t)internal_address,
        value};
    uint8_t spi_status = BSP_SPI_STATUS_OK;

    if (instance == NULL)
    {
        return ICM45686_STATUS_NULL;
    }

    spi_status = BSP_SPI_Transfer_8Bit(instance->spi_instance, tx_buffer, NULL, 4U);
    instance->diagnostics.last_spi_status = spi_status;
    if (spi_status != BSP_SPI_STATUS_OK)
    {
        instance->diagnostics.communication_error_count++;
        ICM45686_Record_First_Error(instance, (uint8_t)internal_address, value, 0U);
        return ICM45686_STATUS_SPI_ERROR;
    }

    BSP_RTOS_Delay_Ms(ICM45686_IREG_WAIT_MS);
    return ICM45686_STATUS_OK;
}

/**
 * @brief 读取一个 ICM45686 间接寄存器
 * @param instance ICM45686 运行实例，不允许为空
 * @param internal_address 带内部空间基地址的 16 位间接寄存器地址
 * @param value 回读值输出指针，不允许为空
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示参数或 SPI 错误
 * @note  写入16位地址并释放CS后触发预取，等待至少4us后再读取 IREG_DATA。
 */
static uint8_t ICM45686_Read_Indirect_Register(
    ICM45686Instance* instance,
    uint16_t internal_address,
    uint8_t* value)
{
    const uint8_t tx_buffer[3] = {
        ICM45686_REG_IREG_ADDR_15_8,
        (uint8_t)(internal_address >> 8U),
        (uint8_t)internal_address};
    uint8_t spi_status = BSP_SPI_STATUS_OK;

    if ((instance == NULL) || (value == NULL))
    {
        return ICM45686_STATUS_NULL;
    }

    spi_status = BSP_SPI_Transfer_8Bit(instance->spi_instance, tx_buffer, NULL, 3U);
    instance->diagnostics.last_spi_status = spi_status;
    if (spi_status != BSP_SPI_STATUS_OK)
    {
        instance->diagnostics.communication_error_count++;
        return ICM45686_STATUS_SPI_ERROR;
    }

    BSP_RTOS_Delay_Ms(ICM45686_IREG_WAIT_MS);
    return ICM45686_Read_Registers(instance, ICM45686_REG_IREG_DATA, value, 1U);
}

/**
 * @brief 回读并校验一个 ICM45686 配置寄存器
 * @param instance ICM45686 运行实例，不允许为空
 * @param register_address 待校验寄存器地址
 * @param expected 经过掩码后的期望值
 * @param mask 参与比较的位掩码
 * @param snapshot 调试期回读快照输出指针，不允许为空
 * @retval ICM45686_STATUS_OK 表示回读一致，其他值表示 SPI 或回读错误
 */
static uint8_t ICM45686_Verify_Register(
    ICM45686Instance* instance,
    uint8_t register_address,
    uint8_t expected,
    uint8_t mask,
    uint8_t* snapshot)
{
    uint8_t actual = 0U;
    uint8_t status = ICM45686_Read_Registers(instance, register_address, &actual, 1U);

    *snapshot = actual;
    if (status != ICM45686_STATUS_OK)
    {
        ICM45686_Record_First_Error(instance, register_address, expected, actual);
        return status;
    }

    if ((actual & mask) != (expected & mask))
    {
        ICM45686_Record_First_Error(instance, register_address, expected, actual);
        return ICM45686_STATUS_VERIFY_ERROR;
    }

    return ICM45686_STATUS_OK;
}

/**
 * @brief 回读并校验一个 ICM45686 间接配置寄存器
 * @param instance ICM45686 运行实例，不允许为空
 * @param internal_address 带内部空间基地址的16位间接寄存器地址
 * @param expected 经过掩码后的期望值
 * @param mask 参与比较的位掩码
 * @param snapshot 调试期回读快照输出指针，不允许为空
 * @retval ICM45686_STATUS_OK 表示回读一致，其他值表示 SPI 或回读错误
 */
static uint8_t ICM45686_Verify_Indirect_Register(
    ICM45686Instance* instance,
    uint16_t internal_address,
    uint8_t expected,
    uint8_t mask,
    uint8_t* snapshot)
{
    uint8_t actual = 0U;
    uint8_t status = ICM45686_Read_Indirect_Register(instance, internal_address, &actual);

    *snapshot = actual;
    if (status != ICM45686_STATUS_OK)
    {
        ICM45686_Record_First_Error(instance, (uint8_t)internal_address, expected, actual);
        return status;
    }

    if ((actual & mask) != (expected & mask))
    {
        ICM45686_Record_First_Error(instance, (uint8_t)internal_address, expected, actual);
        return ICM45686_STATUS_VERIFY_ERROR;
    }

    return ICM45686_STATUS_OK;
}

/**
 * @brief 获取加速度量程对应的灵敏度
 * @param fsr 加速度满量程选择
 * @retval 灵敏度，单位 LSB/g；配置非法时返回 0
 */
static float ICM45686_Get_Accel_Sensitivity(ICM45686_Accel_FSR_e fsr)
{
    static const float sensitivity_table[] = {1024.0f, 2048.0f, 4096.0f, 8192.0f, 16384.0f};

    if (fsr > ICM45686_ACCEL_FSR_2G)
    {
        return 0.0f;
    }

    return sensitivity_table[(uint8_t)fsr];
}

/**
 * @brief 获取陀螺仪量程对应的灵敏度
 * @param fsr 陀螺仪满量程选择
 * @retval 灵敏度，单位 LSB/(deg/s)；配置非法时返回 0
 */
static float ICM45686_Get_Gyro_Sensitivity(ICM45686_Gyro_FSR_e fsr)
{
    static const float sensitivity_table[] = {
        8.2f, 16.4f, 32.8f, 65.5f, 131.0f, 262.0f, 524.3f, 1048.6f, 2097.2f};

    if (fsr > ICM45686_GYRO_FSR_15_625DPS)
    {
        return 0.0f;
    }

    return sensitivity_table[(uint8_t)fsr];
}

/**
 * @brief  初始化一个 ICM45686 运行实例
 * @param  instance 调用者持有的运行实例，不允许为空且首次调用前应清零
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval ICM45686_STATUS_OK 表示初始化成功，其他值表示对应失败原因
 */
uint8_t ICM45686_Register(ICM45686Instance* instance, const ICM45686_Init_Config_s* config)
{
    uint8_t status = ICM45686_STATUS_OK;
    uint8_t reset_value = ICM45686_MISC2_SOFT_RESET;
    uint8_t poll_index = 0U;
    uint8_t accel_config0 = 0U;
    uint8_t gyro_config0 = 0U;

    if ((instance == NULL) || (config == NULL) || (config->spi_instance == NULL))
    {
        return ICM45686_STATUS_NULL;
    }

    if (instance->is_initialized != 0U)
    {
        return ICM45686_STATUS_ALREADY_INIT;
    }

    instance->accel_lsb_per_g = ICM45686_Get_Accel_Sensitivity(config->accel_fsr);
    instance->gyro_lsb_per_dps = ICM45686_Get_Gyro_Sensitivity(config->gyro_fsr);
    if ((instance->accel_lsb_per_g == 0.0f) || (instance->gyro_lsb_per_dps == 0.0f) || ((config->odr < ICM45686_ODR_6400HZ) || (config->odr > ICM45686_ODR_12_5HZ)) || (config->spi_instance->is_initialized == 0U))
    {
        return ICM45686_STATUS_INVALID_CONFIG;
    }

    instance->spi_instance = config->spi_instance;
    instance->diagnostics.last_spi_status = BSP_SPI_STATUS_OK;
    BSP_RTOS_Delay_Ms(ICM45686_POWER_READY_DELAY_MS);

    status = ICM45686_Write_Register(instance, ICM45686_REG_MISC2, ICM45686_MISC2_SOFT_RESET);
    if (status != ICM45686_STATUS_OK)
    {
        return status;
    }

    for (poll_index = 0U; poll_index < ICM45686_RESET_POLL_COUNT; poll_index++)
    {
        BSP_RTOS_Delay_Ms(ICM45686_RESET_POLL_DELAY_MS);
        status = ICM45686_Read_Registers(instance, ICM45686_REG_MISC2, &reset_value, 1U);
        if (status != ICM45686_STATUS_OK)
        {
            ICM45686_Record_First_Error(instance, ICM45686_REG_MISC2, 0U, reset_value);
            return status;
        }

        if ((reset_value & ICM45686_MISC2_SOFT_RESET) == 0U)
        {
            break;
        }
    }

    if ((reset_value & ICM45686_MISC2_SOFT_RESET) != 0U)
    {
        ICM45686_Record_First_Error(instance, ICM45686_REG_MISC2, 0U, reset_value);
        return ICM45686_STATUS_RESET_TIMEOUT;
    }

    status = ICM45686_Verify_Register(
        instance,
        ICM45686_REG_WHO_AM_I,
        ICM45686_WHO_AM_I_VALUE,
        0xFFU,
        &instance->diagnostics.who_am_i);
    if (status != ICM45686_STATUS_OK)
    {
        return (status == ICM45686_STATUS_VERIFY_ERROR) ? ICM45686_STATUS_WHO_AM_I_MISMATCH : status;
    }

    accel_config0 = (uint8_t)(((uint8_t)config->accel_fsr << ICM45686_ACCEL_FSR_SHIFT) | ((uint8_t)config->odr & ICM45686_ODR_MASK));
    gyro_config0 = (uint8_t)(((uint8_t)config->gyro_fsr << ICM45686_GYRO_FSR_SHIFT) | ((uint8_t)config->odr & ICM45686_ODR_MASK));

    status = ICM45686_Write_Indirect_Register(
        instance,
        ICM45686_IREG_SREG_CTRL,
        ICM45686_SREG_DATA_BIG_ENDIAN);
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Write_Register(instance, ICM45686_REG_ACCEL_CONFIG0, accel_config0);
    }
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Write_Register(instance, ICM45686_REG_GYRO_CONFIG0, gyro_config0);
    }
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Write_Register(instance, ICM45686_REG_PWR_MGMT0, ICM45686_PWR_ACCEL_GYRO_LN);
    }
    if (status != ICM45686_STATUS_OK)
    {
        return status;
    }

    BSP_RTOS_Delay_Ms(ICM45686_SENSOR_START_DELAY_MS);

    status = ICM45686_Verify_Indirect_Register(
        instance, ICM45686_IREG_SREG_CTRL, ICM45686_SREG_DATA_BIG_ENDIAN,
        ICM45686_SREG_DATA_BIG_ENDIAN, &instance->diagnostics.sreg_ctrl);
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Verify_Register(
            instance, ICM45686_REG_ACCEL_CONFIG0, accel_config0,
            (uint8_t)(ICM45686_ACCEL_FSR_MASK | ICM45686_ODR_MASK),
            &instance->diagnostics.accel_config0);
    }
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Verify_Register(
            instance, ICM45686_REG_GYRO_CONFIG0, gyro_config0,
            (uint8_t)(ICM45686_GYRO_FSR_MASK | ICM45686_ODR_MASK),
            &instance->diagnostics.gyro_config0);
    }
    if (status == ICM45686_STATUS_OK)
    {
        status = ICM45686_Verify_Register(
            instance, ICM45686_REG_PWR_MGMT0, ICM45686_PWR_ACCEL_GYRO_LN,
            ICM45686_PWR_ACCEL_GYRO_LN, &instance->diagnostics.pwr_mgmt0);
    }
    if (status != ICM45686_STATUS_OK)
    {
        return status;
    }

    instance->is_initialized = 1U;
    return ICM45686_STATUS_OK;
}

/**
 * @brief 轮询读取一次 ICM45686 六轴与温度寄存器
 * @param instance 已成功初始化的运行实例，不允许为空
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示实例状态或 SPI 错误
 */
uint8_t ICM45686_Update(ICM45686Instance* instance)
{
    uint8_t frame[ICM45686_SENSOR_DATA_FRAME_LENGTH] = {0};
    uint8_t status = ICM45686_STATUS_OK;
    uint8_t i = 0U;

    if (instance == NULL)
    {
        return ICM45686_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return ICM45686_STATUS_NOT_INIT;
    }

    status = ICM45686_Read_Registers(
        instance,
        ICM45686_REG_ACCEL_DATA_X1_UI,
        frame,
        ICM45686_SENSOR_DATA_FRAME_LENGTH);
    if (status != ICM45686_STATUS_OK)
    {
        return status;
    }

    (void)memcpy(instance->diagnostics.last_raw_frame, frame, ICM45686_SENSOR_DATA_FRAME_LENGTH);

    for (i = 0U; i < 3U; i++)
    {
        instance->data.accel_raw[i] = (int16_t)(((uint16_t)frame[i * 2U] << 8U) | (uint16_t)frame[(i * 2U) + 1U]);
        instance->data.gyro_raw[i] = (int16_t)(((uint16_t)frame[6U + (i * 2U)] << 8U) | (uint16_t)frame[7U + (i * 2U)]);
        instance->data.accel_g[i] = (float)instance->data.accel_raw[i] / instance->accel_lsb_per_g;
        instance->data.gyro_dps[i] = (float)instance->data.gyro_raw[i] / instance->gyro_lsb_per_dps;
    }

    instance->data.temperature_raw = (int16_t)(((uint16_t)frame[12] << 8U) | (uint16_t)frame[13]);
    instance->data.temperature_c = ((float)instance->data.temperature_raw / 128.0f) + 25.0f;
    instance->data.sample_count++;

    return ICM45686_STATUS_OK;
}

/**
 * @brief 获取最近一次成功轮询得到的数据
 * @param instance 已成功初始化的运行实例，不允许为空
 * @param data 输出数据，由调用者持有，不允许为空
 * @retval ICM45686_STATUS_OK 表示成功，其他值表示参数、状态或尚无数据
 */
uint8_t ICM45686_Get_Data(const ICM45686Instance* instance, ICM45686_Data_s* data)
{
    if ((instance == NULL) || (data == NULL))
    {
        return ICM45686_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return ICM45686_STATUS_NOT_INIT;
    }
    if (instance->data.sample_count == 0U)
    {
        return ICM45686_STATUS_NO_DATA;
    }

    *data = instance->data;
    return ICM45686_STATUS_OK;
}

/**
 * @brief 获取 ICM45686 初始化与通信诊断快照
 * @param instance ICM45686 运行实例，不允许为空
 * @param diagnostics 输出诊断结构体，由调用者持有，不允许为空
 * @note  调试期接口：允许在初始化失败后读取错误上下文。
 */
void ICM45686_Get_Diagnostics(const ICM45686Instance* instance, ICM45686_Diagnostics_s* diagnostics)
{
    if ((instance == NULL) || (diagnostics == NULL))
    {
        return;
    }

    *diagnostics = instance->diagnostics;
}
