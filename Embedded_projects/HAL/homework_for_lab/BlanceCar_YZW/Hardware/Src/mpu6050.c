/*
 * mpu6050.c
 *
 *  Created on: Nov 13, 2019
 *      Author: Bulanov Konstantin
 *
 *  Contact information
 *  -------------------
 *
 *  e-mail   :  leech001@gmail.com
 */
 
/*
 * |---------------------------------------------------------------------------------
 * | Copyright (C) Bulanov Konstantin,2021
 * |
 * | This program is free software: you can redistribute it and/or modify
 * | it under the terms of the GNU General Public License as published by
 * | the Free Software Foundation, either version 3 of the License, or
 * | any later version.
 * |
 * | This program is distributed in the hope that it will be useful,
 * | but WITHOUT ANY WARRANTY; without even the implied warranty of
 * | MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * | GNU General Public License for more details.
 * |
 * | You should have received a copy of the GNU General Public License
 * | along with this program.  If not, see <http://www.gnu.org/licenses/>.
 * |
 * | Kalman filter algorithm used from https://github.com/TKJElectronics/KalmanFilter
 * |---------------------------------------------------------------------------------
 */
 
#include <math.h>
#include "mpu6050.h"
#include "Filter.h"

#define RAD_TO_DEG 57.295779513082320876798154814105  // 弧度转角度的常数 (180/PI)
 
// MPU6050 内部寄存器地址宏定义
#define WHO_AM_I_REG       0x75  // 设备ID寄存器 (用于验证I2C通信是否正常)
#define PWR_MGMT_1_REG     0x6B  // 电源管理寄存器1 (用于唤醒设备、时钟配置)
#define SMPLRT_DIV_REG     0x19  // 采样率分频寄存器 (控制数据输出频率)
#define ACCEL_CONFIG_REG   0x1C  // 加速度计配置寄存器 (设置量程, 如±2g)
#define ACCEL_XOUT_H_REG   0x3B  // 加速度计X轴数据高位寄存器 (读取全部数据的起始地址)
#define TEMP_OUT_H_REG     0x41  // 芯片内部温度数据高位寄存器
#define GYRO_CONFIG_REG    0x1B  // 陀螺仪配置寄存器 (设置量程, 如±250°/s)
#define GYRO_XOUT_H_REG    0x43  // 陀螺仪X轴数据高位寄存器 (单独读取陀螺仪时的起始地址)
 
// Setup MPU6050
// I2C设备地址。由于HAL库要求地址左移1位(包含读写位)，所以0x68 << 1 = 0xD0
#define MPU6050_ADDR 0x68 <<1
const uint16_t i2c_timeout = 100;         // I2C 通信超时时间 (ms)
const double Accel_Z_corrector = 16750.0; // Z轴加速度校准补偿值 (根据具体传感器进行微调，标准应为 16384.0)

volatile uint32_t timer = 0; // 用于记录上一次计算姿态的时间，以计算积分时间差(dt)

// 初始化X轴的卡尔曼滤波器参数
Kalman_t KalmanX = {
    .Q_angle = 0.001f,  // 角度数据置信度(过程噪声方差)
    .Q_bias = 0.003f,   // 陀螺仪漂移置信度
    .R_measure = 0.03f  // 测量噪声方差(加速度计噪声)
};
 
// 初始化Y轴的卡尔曼滤波器参数
Kalman_t KalmanY = {
    .Q_angle = 0.001f,
    .Q_bias = 0.003f,
    .R_measure = 0.03f,
};
 
/**
 * @brief  初始化 MPU6050
 * @param  I2Cx: I2C句柄指针
 * @retval 0表示成功，1表示失败(未检测到设备)
 */
uint8_t MPU6050_Init(I2C_HandleTypeDef *I2Cx)
{
    uint8_t check;
    uint8_t Data;
 
    // 读取 WHO_AM_I 寄存器以检查设备是否存在
    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, WHO_AM_I_REG, 1, &check, 1, i2c_timeout);
 
    if (check == 104) // 104 即 0x68。如果通信正常，传感器会返回这个默认值
    {
        // 配置复位电源管理寄存器：写入0唤醒传感器，并使用默认内部振荡器
        Data = 0;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, PWR_MGMT_1_REG, 1, &Data, 1, i2c_timeout);
 
        // 配置采样率：SMPLRT_DIV = 7。 采样率 = 8kHz / (1 + 7) = 1kHz
        Data = 0x07;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, SMPLRT_DIV_REG, 1, &Data, 1, i2c_timeout);
 
        // 配置加速度计：量程为 ±2g (FS_SEL=0)
        Data = 0x00;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, ACCEL_CONFIG_REG, 1, &Data, 1, i2c_timeout);
 
        // 配置陀螺仪：量程为 ±250 °/s (FS_SEL=0)
        Data = 0x00;
        HAL_I2C_Mem_Write(I2Cx, MPU6050_ADDR, GYRO_CONFIG_REG, 1, &Data, 1, i2c_timeout);
        return 0; // 初始化成功
    }
    return 1; // 初始化失败
}
 
/**
 * @brief  单独读取加速度计数据并进行单位转换
 */
void MPU6050_Read_Accel(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct)
{
    uint8_t Rec_Data[6];
 
    // 从 ACCEL_XOUT_H_REG 连续读取 6 个字节 (X_H, X_L, Y_H, Y_L, Z_H, Z_L)
    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 6, i2c_timeout);
 
    // 将高8位和低8位拼接为 16位有符号整数
    DataStruct->Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
 
    // 将原始数据(RAW)除以灵敏度比例因数。
    // 在 ±2g 量程下，比例因数为 16384.0 LSB/g。所以除以16384.0得到真实的加速度(单位：g)
    DataStruct->Ax = DataStruct->Accel_X_RAW / 16384.0;
    DataStruct->Ay = DataStruct->Accel_Y_RAW / 16384.0;
    DataStruct->Az = (DataStruct->Accel_Z_RAW-750) / Accel_Z_corrector; // Z轴使用自定义补偿因数,并减零偏
}
 
/**
 * @brief  单独读取陀螺仪数据并进行单位转换
 */
void MPU6050_Read_Gyro(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct)
{
    uint8_t Rec_Data[6];

    // 从 GYRO_XOUT_H_REG 连续读取 6 个字节 (X_H, X_L, Y_H, Y_L, Z_H, Z_L)
    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, GYRO_XOUT_H_REG, 1, Rec_Data, 6, i2c_timeout);
 
    // 将高8位和低8位拼接为 16位有符号整数
    DataStruct->Gyro_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Gyro_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Gyro_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
 
    // 将原始数据(RAW)除以灵敏度比例因数。
    // 在 ±250 °/s 量程下，比例因数为 131.0 LSB/(°/s)。除以131.0得到真实角速度(单位: 弧度/秒 或 度/秒)
    DataStruct->Gx = DataStruct->Gyro_X_RAW / 131.0;
    DataStruct->Gy = DataStruct->Gyro_Y_RAW / 131.0;
    DataStruct->Gz = DataStruct->Gyro_Z_RAW / 131.0;
}
 
/**
 * @brief  单独读取温度数据并换算为摄氏度
 */
void MPU6050_Read_Temp(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct)
{
    uint8_t Rec_Data[2];
    int16_t temp;
 
    // 读取 2 字节温度数据
    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, TEMP_OUT_H_REG, 1, Rec_Data, 2, i2c_timeout);
 
    temp = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
    // 芯片手册提供的温度换算公式：Temp = (RAW / 340.0) + 36.53
    DataStruct->Temperature = (float)((int16_t)temp / (float)340.0 + (float)36.53);
}

/**
 * @brief  读取所有数据（加速度、温度、陀螺仪）并执行卡尔曼滤波进行姿态解算
 * @note   通常在定时器中断或固定频率的 RTOS 任务中周期性调用此函数
 */
void MPU6050_Read_All(I2C_HandleTypeDef *I2Cx, MPU6050_t *DataStruct)
{
    uint8_t Rec_Data[14];
    int16_t temp;
 
    // 效率优化：一次性从加速度起始地址连续读取 14 个字节
    // 数据顺序：AccX(2), AccY(2), AccZ(2), Temp(2), GyroX(2), GyroY(2), GyroZ(2)
    HAL_I2C_Mem_Read(I2Cx, MPU6050_ADDR, ACCEL_XOUT_H_REG, 1, Rec_Data, 14, i2c_timeout);
 
    // 拼接 16位 原始数据
    DataStruct->Accel_X_RAW = (int16_t)(Rec_Data[0] << 8 | Rec_Data[1]);
    DataStruct->Accel_Y_RAW = (int16_t)(Rec_Data[2] << 8 | Rec_Data[3]);
    DataStruct->Accel_Z_RAW = (int16_t)(Rec_Data[4] << 8 | Rec_Data[5]);
    temp = (int16_t)(Rec_Data[6] << 8 | Rec_Data[7]);
    DataStruct->Gyro_X_RAW = (int16_t)(Rec_Data[8] << 8 | Rec_Data[9]);
    DataStruct->Gyro_Y_RAW = (int16_t)(Rec_Data[10] << 8 | Rec_Data[11]);
    DataStruct->Gyro_Z_RAW = (int16_t)(Rec_Data[12] << 8 | Rec_Data[13]);
 
    // 数据标定与转换
    DataStruct->Ax = DataStruct->Accel_X_RAW / 16384.0;
    DataStruct->Ay = DataStruct->Accel_Y_RAW / 16384.0;
    DataStruct->Az = (DataStruct->Accel_Z_RAW-750) / Accel_Z_corrector;
    DataStruct->Temperature = (float)((int16_t)temp / (float)340.0 + (float)36.53);
    DataStruct->Gx = DataStruct->Gyro_X_RAW / 131.0;
    DataStruct->Gy = DataStruct->Gyro_Y_RAW / 131.0;
    DataStruct->Gz = DataStruct->Gyro_Z_RAW / 131.0;

    //一阶低通滤波

    filter_1(DataStruct);
    DataStruct->Ay_f1_Angle = DataStruct->Ay_f1 / 16384.0;

    static Butter2LP BW2LP_A;
    float fs2 = 100;//BW2LP_Accel采样频率
    float fc2 = 3;  //BW2LP_Accel截止频率
    Butter2LP_Calc(&BW2LP_A,fs2,fc2);
    Butter2LP_Update(DataStruct,&BW2LP_A);

// 卡尔曼滤波器姿态解算部分
// 1. 计算两次调用之间的时间差 dt（单位：秒）
double dt = (double)(HAL_GetTick() - timer) / 1000;
timer = HAL_GetTick(); // 更新当前时间
    
    // 2. 利用纯加速度数据计算当前的 Roll(横滚角) 和 Pitch(俯仰角)
    double roll;
    // 计算分母，避免除零错误 (X^2 + Z^2 的平方根)
    double roll_sqrt = sqrt(
        DataStruct->Accel_X_RAW * DataStruct->Accel_X_RAW + DataStruct->Accel_Z_RAW * DataStruct->Accel_Z_RAW);
    
    if (roll_sqrt != 0.0){
        // 根据反正切计算 Roll 并转为角度
        roll = atan(DataStruct->Accel_Y_RAW / roll_sqrt) * RAD_TO_DEG;
    }
    else{
        roll = 0.0;
    }
    
    // 利用 atan2 计算 Pitch 并转为角度
    double pitch = atan2(-DataStruct->Accel_X_RAW, DataStruct->Accel_Z_RAW) * RAD_TO_DEG;

    DataStruct->pitch = pitch;
    DataStruct->roll = roll;

// 3. 处理万向节死锁(Gimbal Lock)和越界问题，对 Y 轴进行卡尔曼滤波
if ((pitch < -90 && DataStruct->KalmanAngleY > 90) || (pitch > 90 && DataStruct->KalmanAngleY < -90))
{
    // 如果发生越过±90度翻滚，不走滤波器，用加速度计算值直接重置滤波器状态，防止滤波跑飞
    KalmanY.angle = pitch;
    DataStruct->KalmanAngleY = pitch;
}
else
{
    // 传入当前计算得到的 Pitch 和 提取的 Y轴角速度, 使用卡尔曼滤波得到平滑的角度
    DataStruct->KalmanAngleY = Kalman_getAngle(&KalmanY, pitch, DataStruct->Gy, dt);
}

// 如果 Y 轴(俯仰角)超过90度倒置，由于物理特性陀螺仪X轴的反馈会反向，这里做一个符号纠正
if (fabs(DataStruct->KalmanAngleY) > 90)
    DataStruct->Gx = -DataStruct->Gx;

// 4. 对 X 轴(Roll)进行卡尔曼滤波
DataStruct->KalmanAngleX = Kalman_getAngle(&KalmanX, roll, DataStruct->Gx, dt);

}
 
/**
 * @brief  卡尔曼滤波核心算法
 * @param  Kalman: 卡尔曼状态结构体指针
 * @param  newAngle: 加速度计计算出的新角度 (作为观测值)
 * @param  newRate: 陀螺仪读取出的角速度 (作为预测值)
 * @param  dt: 微分时间，也就是采样间隔
 * @retval 滤波计算后得到的最优角度
 */
double Kalman_getAngle(Kalman_t *Kalman, double newAngle, double newRate, double dt)
{
    // === 步骤 1: 预测当前状态 ===
    // 减去零点漂移误差修正角速度
    double rate = newRate - Kalman->bias;
    // 积分得出先验估计角
    Kalman->angle += dt * rate;
 
    // 更新先验误差协方差矩阵 P
    Kalman->P[0][0] += dt * (dt * Kalman->P[1][1] - Kalman->P[0][1] - Kalman->P[1][0] + Kalman->Q_angle);
    Kalman->P[0][1] -= dt * Kalman->P[1][1];
    Kalman->P[1][0] -= dt * Kalman->P[1][1];
    Kalman->P[1][1] += Kalman->Q_bias * dt;
 
    // === 步骤 2: 计算卡尔曼增益 ===
    // S: 估计误差与测量噪声的协方差之和
    double S = Kalman->P[0][0] + Kalman->R_measure;
    double K[2]; // 卡尔曼增益向量
    K[0] = Kalman->P[0][0] / S;
    K[1] = Kalman->P[1][0] / S;
 
    // === 步骤 3: 使用测量值更新状态 ===
    // y: 实际观测值(加速度计角度)与先验预测值的偏差(Innovation)
    double y = newAngle - Kalman->angle;
    // 计算最优估计角度
    Kalman->angle += K[0] * y;
    // 更新估计出的陀螺仪零点漂移
    Kalman->bias += K[1] * y;
 
    // === 步骤 4: 更新后的误差协方差矩阵 ===
    double P00_temp = Kalman->P[0][0];
    double P01_temp = Kalman->P[0][1];
 
    Kalman->P[0][0] -= K[0] * P00_temp;
    Kalman->P[0][1] -= K[0] * P01_temp;
    Kalman->P[1][0] -= K[1] * P00_temp;
    Kalman->P[1][1] -= K[1] * P01_temp;
 
    // 返回最终解算出的最优角度
    return Kalman->angle;
};

