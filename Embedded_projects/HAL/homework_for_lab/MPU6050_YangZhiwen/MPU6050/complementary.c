//
// Created by YZW on 2026/2/15.
//

#include "complementary.h"
#include <math.h>

// 内部工具函数：将角度归一化到 [-PI, PI] 范围
// 由于角度是周期性的，避免长时间积分导致角度溢出，需要限制在 -π 到 π 之间。
static float NormalizeAngle(float angle) {
    while (angle > M_PI) angle -= 2.0f * M_PI;   // 如果大于π，减2π
    while (angle < -M_PI) angle += 2.0f * M_PI;  // 如果小于-π，加2π
    return angle;
}

// 内部工具函数：将角度归一化到 [0, 2*PI] 范围（用于偏航角）
// 偏航角通常定义在 0~360° 之间，方便使用。
static float NormalizeAnglePositive(float angle) {
    while (angle < 0.0f) angle += 2.0f * M_PI;      // 如果负，加2π直到非负
    while (angle >= 2.0f * M_PI) angle -= 2.0f * M_PI; // 如果≥2π，减2π
    return angle;
}

/**
 * @brief 初始化互补滤波器
 * @param f 滤波器结构体指针
 * @param alpha 滤波系数
 * @param dt 采样周期
 */
void Complementary_Init(ComplementaryFilter *f, float alpha, float dt) {
    f->pitch = 0.0f;
    f->roll  = 0.0f;
    f->yaw   = 0.0f;
    f->alpha = alpha;
    f->dt    = dt;

    // 默认禁用静态检测
    f->use_static_detection = 0;
    f->gyro_trust = 1.0f; // 静止时完全信任陀螺仪（即不抑制），相当于禁用
}

/**
 * @brief 设置静态检测参数
 */
void Complementary_SetStaticDetection(ComplementaryFilter *f, uint8_t enable, float gyro_trust) {
    f->use_static_detection = enable;
    f->gyro_trust = gyro_trust;
}

/**
 * @brief 更新滤波器（核心算法）
 *
 * 步骤：
 * 1. 根据加速度计读数计算当前俯仰角和横滚角（基于重力向量）。
 *    当物体静止或匀速运动时，加速度计只感受到重力，通过三角关系可算出姿态。
 * 2. 根据陀螺仪角速度和采样周期计算角度增量，并对当前角度积分得到陀螺仪估计的角度。
 * 3. 用互补滤波公式融合加速度计角度和陀螺仪积分角度，得到最终俯仰和横滚。
 * 4. 偏航角只由陀螺仪积分得到（无加速度计参考），并可选地在静止时乘以信任系数抑制漂移。
 * 5. 最后将角度归一化到合理范围。
 */
void Complementary_Update(ComplementaryFilter *f,
                          float gx_rad, float gy_rad, float gz_rad,
                          float ax, float ay, float az) {
    // 1. 由加速度计计算俯仰和横滚角 (弧度)
    //    公式来源：假设物体静止时重力指向Z轴负方向（MPU6050默认放置方向）。
    //    横滚角 roll_acc：绕X轴的转角，由Y和Z轴加速度的反正切得到。
    //        atan2(ay, az) 能处理所有象限，结果范围 -π~π。
    //    俯仰角 pitch_acc：绕Y轴的转角，根据X轴加速度和Y/Z合成的水平分量得到。
    //        公式 atan2(-ax, sqrt(ay*ay + az*az)) 中负号是因为当X轴正向抬起时，
    //        加速度计感受到负的X向重力分量，所以取负号使俯仰角向前为正。
    float roll_acc  = atan2f(ay, az);                         // 横滚角 (rad)
    float pitch_acc = atan2f(-ax, sqrtf(ay*ay + az*az));      // 俯仰角 (rad)

    // 2. 陀螺仪积分增量：角速度乘以采样时间得到角度变化量
    float delta_roll  = gx_rad * f->dt;   // 绕X轴角速度 → 横滚增量
    float delta_pitch = gy_rad * f->dt;   // 绕Y轴角速度 → 俯仰增量
    float delta_yaw   = gz_rad * f->dt;   // 绕Z轴角速度 → 偏航增量

    // 3. 互补滤波融合（标准一阶互补滤波）
    //    先对陀螺仪积分角度进行归一化，防止长期积分漂移出范围
    float gyro_roll  = NormalizeAngle(f->roll  + delta_roll);   // 陀螺仪估计的横滚角
    float gyro_pitch = NormalizeAngle(f->pitch + delta_pitch);  // 陀螺仪估计的俯仰角
    float gyro_yaw   = f->yaw + delta_yaw;  // 偏航暂不归一化，在最后处理（因为它是0~2π）

    // 互补滤波公式：融合角度 = 陀螺仪积分*(1-alpha) + 加速度计角度*alpha
    // 这里的alpha是滤波系数，决定了加速度计的权重。alpha越大，响应越快，但对加速度噪声敏感。
    //100hz的经典值是0.98 0.02，应该哪里有问题，我调至少要0.8 0.2才能响应快一点
    f->roll  = gyro_roll  * (1.0f - f->alpha) + roll_acc  * f->alpha;
    f->pitch = gyro_pitch * (1.0f - f->alpha) + pitch_acc * f->alpha;

    // 4. 偏航角处理（无加速度计修正，仅积分）
    //    如果有静态检测，则在静止时降低陀螺仪积分信任度，减少漂移
    if (f->use_static_detection) {
        // 简单静止检测：计算加速度模值，如果接近1g（重力加速度），则认为物体静止。
        // 这里假设传感器量程已配置为±2g，且重力约1g。
        float accel_magnitude = sqrtf(ax*ax + ay*ay + az*az);
        const float static_threshold = 0.1f;  // 允许偏差 ±0.1g
        if (fabsf(accel_magnitude - 1.0f) < static_threshold) {
            // 静止时，偏航积分乘以信任系数（例如 0.99），缓慢衰减，抑制漂移
            // 相当于给陀螺仪积分一个衰减因子，避免零偏累积。
            gyro_yaw = f->yaw + delta_yaw * f->gyro_trust;
        }
    }
    f->yaw = gyro_yaw;   // 更新偏航角

    // 5. 角度归一化，防止数值溢出
    f->roll  = NormalizeAngle(f->roll);               // 横滚和俯仰保持在 -π~π
    f->pitch = NormalizeAngle(f->pitch);
    f->yaw   = NormalizeAnglePositive(f->yaw);        // 偏航角保持在 0~2π
}

/**
 * @brief 获取欧拉角（度）
 */
void Complementary_GetEuler(ComplementaryFilter *f, float *pitch, float *roll, float *yaw) {
    // 弧度转度：乘以 180/π
    *pitch = f->pitch * (180.0f / M_PI);
    *roll  = f->roll  * (180.0f / M_PI);
    *yaw   = f->yaw   * (180.0f / M_PI);
}