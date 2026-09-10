//
// Created by YZW on 2026/2/15.
//

#ifndef MPU6050_0211_COMPLEMENTARY_H
#define MPU6050_0211_COMPLEMENTARY_H

#include <stdint.h>

/**
 * @brief 互补滤波器结构体
 *
 * 该结构体保存了滤波器的状态和参数，用于融合加速度计和陀螺仪数据，
 * 估计出稳定的姿态角（俯仰、横滚、偏航）。
 */
typedef struct {
    // 内部状态（弧度）
    float pitch;       // 俯仰角 (rad)，绕Y轴旋转的角度，后倾为正
    float roll;        // 横滚角 (rad)，绕X轴旋转的角度，左倾为正
    float yaw;         // 偏航角 (rad)，绕Z轴旋转的角度，范围0~2π

    float alpha;       // 滤波系数 (0~1)，决定加速度计和陀螺仪的权重。
                       // alpha越大，加速度计贡献越大，响应快但噪声大；
                       // alpha越小，陀螺仪贡献越大，平滑但漂移。
                       // 典型值 0.02~0.1 实际测试为了响应快一点至少要0.2

    float dt;          // 采样周期 (秒)，即两次更新之间的时间间隔，用于积分

    // 静态漂移抑制参数（可选）
    float gyro_trust;  // 静止时陀螺仪信任系数，0~1。
                       // 当静止检测启用时，偏航角积分乘以该系数，可缓慢衰减积分漂移。
                       // 0表示完全不信任陀螺仪（即静止时偏航不变），1表示完全信任（正常积分）。
    uint8_t use_static_detection; // 是否启用静态检测（1启用，0禁用）
} ComplementaryFilter;

/**
 * @brief 初始化互补滤波器
 * @param f 滤波器结构体指针，指向要初始化的结构体
 * @param alpha 滤波系数 (0~1)，越大加速度计权重越高
 * @param dt 采样周期 (秒)
 *
 * 初始化时将姿态角置零，保存滤波系数和采样周期，并默认关闭静态检测。
 */
void Complementary_Init(ComplementaryFilter *f, float alpha, float dt);

/**
 * @brief 更新滤波器（使用加速度计和陀螺仪数据）
 * @param f 滤波器结构体指针
 * @param gx_rad 绕X轴角速度 (rad/s)，即陀螺仪测量的横滚角速度
 * @param gy_rad 绕Y轴角速度 (rad/s)，即陀螺仪测量的俯仰角速度
 * @param gz_rad 绕Z轴角速度 (rad/s)，即陀螺仪测量的偏航角速度
 * @param ax 加速度X分量 (g)，通常来自MPU6050的X轴加速度，单位g
 * @param ay 加速度Y分量 (g)
 * @param az 加速度Z分量 (g)
 *
 * 该函数是互补滤波的核心，首先从加速度计计算出当前的俯仰和横滚角（基于重力方向），
 * 然后用陀螺仪积分得到角度增量，最后通过互补滤波融合两者，得到估计的姿态角。
 * 偏航角仅由陀螺仪积分得到，因为加速度计无法提供偏航信息。
 */
void Complementary_Update(ComplementaryFilter *f,
                          float gx_rad, float gy_rad, float gz_rad,
                          float ax, float ay, float az);

/**
 * @brief 获取欧拉角（度）
 * @param f 滤波器结构体指针
 * @param pitch 俯仰角 (度) 输出指针
 * @param roll  横滚角 (度) 输出指针
 * @param yaw   偏航角 (度) 输出指针
 *
 * 将内部存储的弧度角度转换为度，方便输出显示。
 */
void Complementary_GetEuler(ComplementaryFilter *f, float *pitch, float *roll, float *yaw);

/**
 * @brief 设置静态漂移抑制参数（可选）
 * @param f 滤波器结构体指针
 * @param enable 1启用静态检测，0禁用
 * @param gyro_trust 静止时陀螺仪信任系数 (0~1)，0表示完全依赖加速度计修正（偏航不积分）
 *
 * 静态检测用于减少偏航角在静止时的漂移。当检测到物体静止时，降低陀螺仪积分的权重，
 * 从而抑制零偏引起的累积误差。此功能需要外部调用启用。
 */
void Complementary_SetStaticDetection(ComplementaryFilter *f, uint8_t enable, float gyro_trust);

#endif //MPU6050_0211_COMPLEMENTARY_H