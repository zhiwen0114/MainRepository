//
// Created by YZW on 2026/2/14.
//

#include "mpu6050.h"

// 内部静态函数：写一个字节到指定寄存器
// 参数：hi2c I2C句柄，reg 寄存器地址，data 要写入的数据
// 返回值：HAL_StatusTypeDef
static HAL_StatusTypeDef MPU6050_WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t data) {
    // HAL_I2C_Mem_Write：向I2C设备的指定内存地址写入数据
    // hi2c：I2C句柄
    // MPU6050_ADDR：设备地址
    // reg：内存地址（寄存器）
    // I2C_MEMADD_SIZE_8BIT：地址为8位
    // &data：要写入的数据指针
    // 1：数据长度1字节
    // HAL_MAX_DELAY：超时时间，无限等待
    return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, HAL_MAX_DELAY);
}

// 内部静态函数：从指定寄存器读一个字节
// 参数：hi2c I2C句柄，reg 寄存器地址，data 存放读取数据的指针
// 返回值：HAL_StatusTypeDef
static HAL_StatusTypeDef MPU6050_ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data) {
    return HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, data, 1, HAL_MAX_DELAY);
}

// 内部静态函数：从起始寄存器连续读取多个字节（突发读）
// 参数：hi2c I2C句柄，startReg 起始寄存器地址，pData 存放数据的缓冲区，len 读取字节数
// 返回值：HAL_StatusTypeDef
static HAL_StatusTypeDef MPU6050_ReadBurst(I2C_HandleTypeDef *hi2c, uint8_t startReg, uint8_t *pData, uint16_t len) {
    return HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, startReg, I2C_MEMADD_SIZE_8BIT, pData, len, HAL_MAX_DELAY);
}

/**
 * @brief 初始化MPU6050
 * @param hi2c I2C句柄
 * @param accelRange 加速度计量程
 * @param gyroRange 陀螺仪量程
 * @return 0成功，非0错误
 */
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c, AccelRange accelRange, GyroRange gyroRange) {
    HAL_StatusTypeDef res;
    uint8_t whoami = 0;

    // 1. 读取WHO_AM_I寄存器，验证芯片是否存在且正确
    res = MPU6050_ReadReg(hi2c, MPU6050_WHO_AM_I, &whoami);
    if (res != HAL_OK) return MPU6050_ERR_NO_DEVICE;  // I2C通信失败
    // WHO_AM_I的值通常为0x68（当AD0接地）或0x69（AD0接VCC），两者都允许
    //经测试这颗芯片是0x70，非典型地址
    if (whoami != 0x68 && whoami != 0x70) {
        // 如果读出的ID不对，可能连接错误或芯片损坏
        return MPU6050_ERR_WHOAMI;
    }

    // 2. 唤醒设备：电源管理寄存器1的bit6是睡眠位，写0唤醒
    //    默认上电后处于睡眠模式，需要唤醒才能正常读取数据
    res = MPU6050_WriteReg(hi2c, MPU6050_PWR_MGMT_1, 0x00);
    if (res != HAL_OK) return MPU6050_ERR_WRITE;

    // 3. 设置采样率分频器（SMPLRT_DIV）
    //    当DLPF禁用时，采样率 = 8kHz / (1 + SMPLRT_DIV)，这里设为0表示8kHz
    //    实际应用中可调整，此处使用默认8kHz
    res = MPU6050_WriteReg(hi2c, MPU6050_SMPLRT_DIV, 0x00);
    if (res != HAL_OK) return MPU6050_ERR_WRITE;

    // 4. 配置数字低通滤波器（CONFIG寄存器）
    //    bit2-0配置DLPF，0表示无滤波（带宽最大），这里使用无滤波
    res = MPU6050_WriteReg(hi2c, MPU6050_CONFIG, 0x00);
    if (res != HAL_OK) return MPU6050_ERR_WRITE;

    // 5. 配置陀螺仪量程（GYRO_CONFIG寄存器）
    //    量程值需要左移3位，因为FS_SEL位在bit4-3（即左移3位）
    //    例如 GFS_250DPS=0，左移3后为0，写入即可。
    res = MPU6050_WriteReg(hi2c, MPU6050_GYRO_CONFIG, gyroRange << 3);
    if (res != HAL_OK) return MPU6050_ERR_WRITE;

    // 6. 配置加速度计量程（ACCEL_CONFIG寄存器）
    //    同理，AFS_SEL也在bit4-3，左移3位
    res = MPU6050_WriteReg(hi2c, MPU6050_ACCEL_CONFIG, accelRange << 3);
    if (res != HAL_OK) return MPU6050_ERR_WRITE;

    return MPU6050_OK; // 所有步骤成功
}

/**
 * @brief 读取所有传感器数据（加速度、温度、陀螺仪）
 * @param hi2c I2C句柄
 * @param ax,ay,az 加速度原始值指针
 * @param gx,gy,gz 陀螺仪原始值指针
 * @param temp 温度原始值指针
 * @return HAL_StatusTypeDef
 *
 * MPU6050的加速度、温度、陀螺仪数据寄存器从0x3B开始连续排列，共14字节：
 * ACCEL_XOUT_H, ACCEL_XOUT_L, ACCEL_YOUT_H, ACCEL_YOUT_L, ACCEL_ZOUT_H, ACCEL_ZOUT_L,
 * TEMP_OUT_H, TEMP_OUT_L,
 * GYRO_XOUT_H, GYRO_XOUT_L, GYRO_YOUT_H, GYRO_YOUT_L, GYRO_ZOUT_H, GYRO_ZOUT_L.
 * 通过一次突发读取出所有14字节，然后解析成16位有符号整数。
 */
HAL_StatusTypeDef MPU6050_Read_All(I2C_HandleTypeDef *hi2c, int16_t *ax, int16_t *ay, int16_t *az,
                                   int16_t *gx, int16_t *gy, int16_t *gz, int16_t *temp) {
    uint8_t buf[14];
    HAL_StatusTypeDef res = MPU6050_ReadBurst(hi2c, MPU6050_ACCEL_XOUT_H, buf, 14);
    if (res != HAL_OK) return res;

    // 组合高8位和低8位为16位有符号数
    *ax = (int16_t)((buf[0] << 8) | buf[1]);   // 加速度X：高字节在buf[0]，低字节在buf[1]
    *ay = (int16_t)((buf[2] << 8) | buf[3]);   // 加速度Y
    *az = (int16_t)((buf[4] << 8) | buf[5]);   // 加速度Z
    *temp = (int16_t)((buf[6] << 8) | buf[7]); // 温度
    *gx = (int16_t)((buf[8] << 8) | buf[9]);   // 陀螺仪X
    *gy = (int16_t)((buf[10] << 8) | buf[11]); // 陀螺仪Y
    *gz = (int16_t)((buf[12] << 8) | buf[13]); // 陀螺仪Z

    return HAL_OK;
}

/**
 * @brief 转换加速度原始值为g值
 * @param raw 原始16位ADC值
 * @param accel_g 输出g值的指针
 * @param range 当前配置的量程，用于选择正确的比例因子
 *
 * 比例因子：不同量程下，每个LSB代表的加速度值不同。
 * 例如±2g量程下，灵敏度为16384 LSB/g，即 raw / 16384 = 加速度(g)
 */
void MPU6050_Convert_Accel(int16_t raw, float *accel_g, AccelRange range) {
    float scale;
    switch (range) {
        case AFS_2G:  scale = 16384.0f; break; // LSB/g
        case AFS_4G:  scale = 8192.0f;  break;
        case AFS_8G:  scale = 4096.0f;  break;
        case AFS_16G: scale = 2048.0f;  break;
        default:      scale = 16384.0f; break; // 默认2g
    }
    *accel_g = (float)raw / scale;
}

/**
 * @brief 转换陀螺仪原始值为°/s
 * @param raw 原始16位ADC值
 * @param gyro_dps 输出角速度（度/秒）的指针
 * @param range 当前配置的量程
 *
 * 比例因子：例如±250°/s量程下，灵敏度为131 LSB/(°/s)
 */
void MPU6050_Convert_Gyro(int16_t raw, float *gyro_dps, GyroRange range) {
    float scale;
    switch (range) {
        case GFS_250DPS:  scale = 131.0f; break; // LSB/(°/s)
        case GFS_500DPS:  scale = 65.5f;  break;
        case GFS_1000DPS: scale = 32.8f;  break;
        case GFS_2000DPS: scale = 16.4f;  break;
        default:          scale = 131.0f; break;
    }
    *gyro_dps = (float)raw / scale;
}

/**
 * @brief 转换温度原始值为摄氏度
 * @param raw 原始16位ADC值
 * @param temp_c 输出温度（℃）的指针
 *
 * 温度计算公式来自数据手册：Temperature (℃) = (raw / 340) + 36.53
 */
void MPU6050_Convert_Temp(int16_t raw, float *temp_c) {
    *temp_c = ((float)raw / 340.0f) + 36.53f;
}