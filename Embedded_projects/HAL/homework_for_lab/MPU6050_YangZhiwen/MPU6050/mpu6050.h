//
// Created by YZW on 2026/2/14.
//

#ifndef MPU6050_0211_MPU6050_H
#define MPU6050_0211_MPU6050_H

#include "main.h"  // 包含HAL库头文件，以便使用I2C_HandleTypeDef和HAL_StatusTypeDef

// MPU6050 I2C地址 (AD0接地为0x68，接VCC为0x69)
// 注意：HAL库的I2C地址需要左移一位，因为HAL使用的是8位地址格式（7位地址左移1位，最后一位表示读写方向）。
#define MPU6050_ADDR         0x68<<1

// 错误码定义，用于初始化函数返回
#define MPU6050_OK           0   // 成功
#define MPU6050_ERR_NO_DEVICE 1   // 读取WHO_AM_I失败（I2C通信问题）
#define MPU6050_ERR_WHOAMI   2   // WHO_AM_I寄存器值不匹配（可能芯片损坏或连接错误）
#define MPU6050_ERR_WRITE    3   // 写入寄存器失败（I2C写错误）

// 常用寄存器地址（具体可参考MPU6050数据手册）
#define MPU6050_SMPLRT_DIV   0x19   // 采样率分频器，用于设置输出速率
#define MPU6050_CONFIG       0x1A   // 配置寄存器，设置数字低通滤波器（DLPF）和Fsync
#define MPU6050_GYRO_CONFIG  0x1B   // 陀螺仪配置寄存器，设置量程和自检
#define MPU6050_ACCEL_CONFIG 0x1C   // 加速度计配置寄存器，设置量程和自检
#define MPU6050_PWR_MGMT_1   0x6B   // 电源管理寄存器1，用于复位、睡眠、选择时钟源等
#define MPU6050_WHO_AM_I     0x75   // 芯片ID寄存器（只读），固定为0x68或0x70
#define MPU6050_ACCEL_XOUT_H 0x3B   // 加速度计X轴高字节寄存器，也是连续读取的起始地址（共14字节）

// 加速度计量程枚举
// 通过配置ACCEL_CONFIG寄存器的bit3-4来选择量程。
// 不同量程对应不同的灵敏度，转换时需要除以对应的LSB/g值。
typedef enum {
    AFS_2G  = 0x00,  // ±2g
    AFS_4G  = 0x01,  // ±4g
    AFS_8G  = 0x02,  // ±8g
    AFS_16G = 0x03   // ±16g
} AccelRange;

// 陀螺仪量程枚举
// 通过配置GYRO_CONFIG寄存器的bit3-4来选择量程。
typedef enum {
    GFS_250DPS  = 0x00,  // ±250 °/s
    GFS_500DPS  = 0x01,  // ±500 °/s
    GFS_1000DPS = 0x02,  // ±1000 °/s
    GFS_2000DPS = 0x03   // ±2000 °/s
} GyroRange;

// 初始化MPU6050
// 参数：hi2c I2C句柄，accelRange 加速度计量程，gyroRange 陀螺仪量程
// 返回值：0成功，非0错误码（见上方宏定义）
uint8_t MPU6050_Init(I2C_HandleTypeDef *hi2c, AccelRange accelRange, GyroRange gyroRange);

// 读取原始数据函数
// 这些函数一次性读取对应的寄存器，将16位原始数据（高8位+低8位）存入指针变量。
// 返回值：HAL_StatusTypeDef，HAL_OK表示成功，否则失败。
HAL_StatusTypeDef MPU6050_Read_Accel(I2C_HandleTypeDef *hi2c, int16_t *ax, int16_t *ay, int16_t *az);
HAL_StatusTypeDef MPU6050_Read_Gyro(I2C_HandleTypeDef *hi2c, int16_t *gx, int16_t *gy, int16_t *gz);
HAL_StatusTypeDef MPU6050_Read_Temp(I2C_HandleTypeDef *hi2c, int16_t *temp);
HAL_StatusTypeDef MPU6050_Read_All(I2C_HandleTypeDef *hi2c, int16_t *ax, int16_t *ay, int16_t *az,
                                   int16_t *gx, int16_t *gy, int16_t *gz, int16_t *temp);

// 数据转换（原始值转物理单位）
// 将原始ADC值转换为实际的加速度（g）、角速度（°/s）和温度（℃）
void MPU6050_Convert_Accel(int16_t raw, float *accel_g, AccelRange range);
void MPU6050_Convert_Gyro(int16_t raw, float *gyro_dps, GyroRange range);
void MPU6050_Convert_Temp(int16_t raw, float *temp_c);

#endif //MPU6050_0211_MPU6050_H