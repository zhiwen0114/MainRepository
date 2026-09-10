//
// Created by YZW on 2026/8/3.
//

#ifndef IMU_APP_H
#define IMU_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

    /**
     * @brief 最近一次 BMI088 加速度，顺序为 X/Y/Z，单位 m/s^2。
     */
    extern volatile float g_imu_accel_m_s2[3];

    /**
     * @brief 最近一次 BMI088 角速度，顺序为 X/Y/Z，单位 rad/s。
     */
    extern volatile float g_imu_gyro_rad_s[3];

    /**
     * @brief BMI088 温度，单位 degC。
     */
    extern volatile float g_imu_temperature_deg_c;

    /**
     * @brief EKF 欧拉角，顺序为 yaw/roll/pitch，单位 rad。
     */
    extern volatile float g_imu_euler_rad[3];

    /**
     * @brief 实际送入 EKF 的更新周期，单位 s。
     */
    extern volatile float g_imu_dt_s;

    /**
     * @brief CMSIS-DSP 运算状态，0 表示 ARM_MATH_SUCCESS。
     */
    extern volatile int32_t g_imu_ekf_status;

    /**
     * @brief 初始化 BMI088 和四元数 EKF。
     */
    void Imu_AppInit(void);

    /**
     * @brief 采集一帧 BMI088 数据并更新一次姿态。
     */
    void Imu_AppUpdate(void);

    /**
     * @brief 经过二阶低通后的加速度，顺序 X/Y/Z，单位 m/s^2。
     */
    extern volatile float g_imu_accel_lpf_m_s2[3];

    /**
     * @brief 经过二阶低通后的角速度，顺序 X/Y/Z，单位 rad/s。
     */
    extern volatile float g_imu_gyro_lpf_rad_s[3];



    //统计零偏用的
    extern volatile uint8_t g_imu_gyro_calibration_done;
    extern volatile uint32_t g_imu_gyro_calibration_count;

    /* 减去学长默认补偿后的静态平均角速度，单位 rad/s。 */
    extern volatile float g_imu_gyro_bias_mean_rad_s[3];

    /* 静态角速度标准差，单位 rad/s。 */
    extern volatile float g_imu_gyro_noise_std_rad_s[3];
    //统计零偏用的

    /**
     * @brief 运行时零漂补偿后的陀螺仪角速度，单位 rad/s。
     */
    extern volatile float g_imu_gyro_corrected_rad_s[3];


#ifdef __cplusplus
}
#endif

#endif