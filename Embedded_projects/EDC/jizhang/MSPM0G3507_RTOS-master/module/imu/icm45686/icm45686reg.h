/**
 ******************************************************************************
 * @file    icm45686reg.h
 * @author  Xun Wei
 * @brief   ICM45686 寄存器地址与指令定义
 * @note    本文件属于 module 层，只保存当前初始化与寄存器轮询所需的寄存器、位域和值。
 *          FIFO、中断和 APEX 相关定义应在对应功能测试用例确认后再增加。
 ******************************************************************************
 */

#ifndef ICM45686REG_H
#define ICM45686REG_H

#define ICM45686_SPI_READ_FLAG 0x80U          /**< SPI 读指令标志，地址 bit7 置 1 */
#define ICM45686_SPI_WRITE_ADDRESS_MASK 0x7FU /**< SPI 写指令地址掩码，地址 bit7 清 0 */

#define ICM45686_REG_ACCEL_DATA_X1_UI 0x00U /**< 加速度 X 轴高字节，也是 14 字节轮询帧起始地址 */
#define ICM45686_REG_ACCEL_DATA_X0_UI 0x01U /**< 加速度 X 轴低字节 */
#define ICM45686_REG_ACCEL_DATA_Y1_UI 0x02U /**< 加速度 Y 轴高字节 */
#define ICM45686_REG_ACCEL_DATA_Y0_UI 0x03U /**< 加速度 Y 轴低字节 */
#define ICM45686_REG_ACCEL_DATA_Z1_UI 0x04U /**< 加速度 Z 轴高字节 */
#define ICM45686_REG_ACCEL_DATA_Z0_UI 0x05U /**< 加速度 Z 轴低字节 */
#define ICM45686_REG_GYRO_DATA_X1_UI 0x06U  /**< 角速度 X 轴高字节 */
#define ICM45686_REG_GYRO_DATA_X0_UI 0x07U  /**< 角速度 X 轴低字节 */
#define ICM45686_REG_GYRO_DATA_Y1_UI 0x08U  /**< 角速度 Y 轴高字节 */
#define ICM45686_REG_GYRO_DATA_Y0_UI 0x09U  /**< 角速度 Y 轴低字节 */
#define ICM45686_REG_GYRO_DATA_Z1_UI 0x0AU  /**< 角速度 Z 轴高字节 */
#define ICM45686_REG_GYRO_DATA_Z0_UI 0x0BU  /**< 角速度 Z 轴低字节 */
#define ICM45686_REG_TEMP_DATA1_UI 0x0CU    /**< 温度高字节 */
#define ICM45686_REG_TEMP_DATA0_UI 0x0DU    /**< 温度低字节 */
#define ICM45686_REG_PWR_MGMT0 0x10U        /**< 加速度计与陀螺仪工作模式配置 */
#define ICM45686_REG_ACCEL_CONFIG0 0x1BU    /**< 加速度量程与输出数据率配置 */
#define ICM45686_REG_GYRO_CONFIG0 0x1CU     /**< 陀螺仪量程与输出数据率配置 */
#define ICM45686_REG_WHO_AM_I 0x72U         /**< 芯片身份寄存器 */
#define ICM45686_REG_IREG_ADDR_15_8 0x7CU   /**< 间接寄存器内部地址高字节 */
#define ICM45686_REG_IREG_ADDR_7_0 0x7DU    /**< 间接寄存器内部地址低字节 */
#define ICM45686_REG_IREG_DATA 0x7EU        /**< 间接寄存器读写数据端口 */
#define ICM45686_REG_MISC2 0x7FU            /**< 软复位与间接寄存器访问状态 */

#define ICM45686_IREG_IPREG_TOP1_BASE 0xA200U                           /**< IPREG_TOP1 间接寄存器空间基地址 */
#define ICM45686_IREG_SREG_CTRL (ICM45686_IREG_IPREG_TOP1_BASE + 0x67U) /**< 数据端序控制内部地址 0xA267 */

#define ICM45686_WHO_AM_I_VALUE 0xE9U         /**< ICM45686 固定芯片身份值 */
#define ICM45686_SENSOR_DATA_FRAME_LENGTH 14U /**< 六轴与温度寄存器连续帧长度，单位 byte */

#define ICM45686_PWR_GYRO_LN (0x03U << 2U)                                        /**< 陀螺仪低噪声模式 */
#define ICM45686_PWR_ACCEL_LN 0x03U                                               /**< 加速度计低噪声模式 */
#define ICM45686_PWR_ACCEL_GYRO_LN (ICM45686_PWR_GYRO_LN | ICM45686_PWR_ACCEL_LN) /**< 六轴低噪声模式 */

#define ICM45686_SREG_DATA_BIG_ENDIAN (1U << 1U) /**< 传感器寄存器数据采用大端格式 */
#define ICM45686_MISC2_SOFT_RESET (1U << 1U)     /**< 写 1 触发软复位，完成后硬件自动清零 */

#define ICM45686_ACCEL_FSR_SHIFT 4U   /**< ACCEL_CONFIG0 量程字段位移 */
#define ICM45686_ACCEL_FSR_MASK 0x70U /**< ACCEL_CONFIG0 量程字段掩码 */
#define ICM45686_GYRO_FSR_SHIFT 4U    /**< GYRO_CONFIG0 量程字段位移 */
#define ICM45686_GYRO_FSR_MASK 0xF0U  /**< GYRO_CONFIG0 量程字段掩码 */
#define ICM45686_ODR_MASK 0x0FU       /**< ACCEL/GYRO_CONFIG0 输出数据率字段掩码 */

#endif /* ICM45686REG_H */
