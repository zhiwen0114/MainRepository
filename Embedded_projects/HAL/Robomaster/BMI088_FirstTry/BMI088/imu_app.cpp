//
// Created by YZW on 2026/8/3.
//
/**
 * @file imu_app.cpp
 * @brief BMI088、滤波和姿态解算的最小调用入口。
 */

#include "imu_app.h"

#include <array>
#include <cstdint>
#include <optional>

#include "BMI088.hpp"
#include "Quaternion.hpp"
#include "delay.hpp"
#include "spi.hpp"

extern "C"
{
#include "main.h"
#include "spi.h"
#include "lpf2.h"
#include "usart.h"
#include "VOFA_JustFloat.h"
}

/* 供调试器直接观察的运行数据。 */
volatile float g_imu_accel_m_s2[3]{};
volatile float g_imu_gyro_rad_s[3]{};
volatile float g_imu_temperature_deg_c{};
volatile float g_imu_euler_rad[3]{};
volatile float g_imu_dt_s{};
volatile int32_t g_imu_ekf_status{};
volatile float g_imu_accel_lpf_m_s2[3]{};
volatile float g_imu_gyro_lpf_rad_s[3]{};

//统计零偏用的
volatile uint8_t g_imu_gyro_calibration_done{};
volatile uint32_t g_imu_gyro_calibration_count{};
volatile float g_imu_gyro_bias_mean_rad_s[3]{};
volatile float g_imu_gyro_noise_std_rad_s[3]{};

volatile float g_imu_gyro_corrected_rad_s[3]{};

namespace {
    std::optional<BMI088> bmi088;
    std::optional<quaternionType> quaternion_ekf;

    uint32_t last_tick_ms{};
    std::array<Lpf2Filter, 3> accel_lpf{};
    std::array<Lpf2Filter, 3> gyro_lpf{};

    void InitLpf(void)
    {
        //采样率500hz
        //accel截止频率30hz  gyro截止频率80hz 阻尼Q = 0.7071
        for (auto &filter : accel_lpf)
        {
            Lpf2_Init(  &filter,
                        0.0278597661f,
                        0.0557195322f,
                        0.0278597661f,
                        -1.4754804436f,
                        0.5869195081f);
        }
        //80hz
        for (auto &filter : gyro_lpf)
        {
            Lpf2_Init(  &filter,
                        0.0278597661f,
                        0.0557195322f,
                        0.0278597661f,
                        -1.4754804436f,
                        0.5869195081f);
        }
    }
    /**
     * @brief EKF 状态转移矩阵 A 的初值。
     *
     * 6 个状态依次为 q0、q1、q2、q3、gyro_x_bias、gyro_y_bias。
     * 初始使用单位矩阵，动态项由 Quaternion 每拍更新。
     */
    constexpr std::array<float, 36> quaternion_a
    {
        1, 0, 0, 0, 0, 0,0, 1, 0, 0, 0, 0,
        0, 0, 1, 0, 0, 0,0, 0, 0, 1, 0, 0,
        0, 0, 0, 0, 1, 0,0, 0, 0, 0, 0, 1,
    };

    /**
     * @brief EKF 先验误差协方差矩阵 P 的初值。
     */
    constexpr std::array<float, 36> quaternion_p{
        100000, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f,
        0.1f, 100000, 0.1f, 0.1f, 0.1f, 0.1f,
        0.1f, 0.1f, 100000, 0.1f, 0.1f, 0.1f,
        0.1f, 0.1f, 0.1f, 100000, 0.1f, 0.1f,
        0.1f, 0.1f, 0.1f, 0.1f, 100, 0.1f,
        0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 100,
    };
    /**
     * 参数依次为：
     * 四元数过程噪声、零漂过程噪声、加速度观测噪声、
     * 零漂协方差渐消因子、A 初值、P 初值。
     */
    constexpr quaternionConfigType quaternion_config{
        10.0f,
        0.001f,
        1000000.0f,
        0.9996f,
        quaternion_a,
        quaternion_p,
    };


    //统计零偏用的
    constexpr uint32_t gyro_calibration_sample_count = 1000U;

    bool gyro_calibration_active{};
    float gyro_sum[3]{};
    float gyro_square_sum[3]{};

    void StartGyroCalibration(void)
    {
        gyro_calibration_active = true;
        g_imu_gyro_calibration_done = 0U;
        g_imu_gyro_calibration_count = 0U;

        for (uint8_t axis = 0U; axis < 3U; axis++)
        {
            gyro_sum[axis] = 0.0f;
            gyro_square_sum[axis] = 0.0f;
            g_imu_gyro_bias_mean_rad_s[axis] = 0.0f;
            g_imu_gyro_noise_std_rad_s[axis] = 0.0f;
        }
    }

    void UpdateGyroCalibration(const bmi088Config::Output &sensor)
    {
        if (!gyro_calibration_active)
        {
            return;
        }

        const float gyro[3]{
            sensor.x_gyro,
            sensor.y_gyro,
            sensor.z_gyro,
        };

        for (uint8_t axis = 0U; axis < 3U; axis++)
        {
            gyro_sum[axis] += gyro[axis];
            gyro_square_sum[axis] += gyro[axis] * gyro[axis];
        }

        g_imu_gyro_calibration_count++;

        if (g_imu_gyro_calibration_count <
            gyro_calibration_sample_count)
        {
            return;
        }

        const float sample_count =
            static_cast<float>(gyro_calibration_sample_count);

        for (uint8_t axis = 0U; axis < 3U; axis++)
        {
            const float mean = gyro_sum[axis] / sample_count;

            float variance =
                gyro_square_sum[axis] / sample_count - mean * mean;

            if (variance < 0.0f)
            {
                variance = 0.0f;
            }

            g_imu_gyro_bias_mean_rad_s[axis] = mean;
            g_imu_gyro_noise_std_rad_s[axis] = sqrtf(variance);
        }

        gyro_calibration_active = false;
        g_imu_gyro_calibration_done = 1U;
    }
    //统计零偏用的

}
/**
 * @brief 初始化 IMU 调用模块。
 */
void Imu_AppInit(void)
{
    /*
     * 两个逻辑 SPI 实例共用 SPI2，但分别控制加速度计和
     * 陀螺仪的 CS 引脚。
     */
    auto *accel_spi = Spi::Register({
        &hspi2,
        ACC_CS_GPIO_Port,
        ACC_CS_Pin,
        nullptr,
        nullptr,
    });

    auto *gyro_spi = Spi::Register({
        &hspi2,
        GYRO_CS_GPIO_Port,
        GYRO_CS_Pin,
        nullptr,
        nullptr,
    });

    /*
     * 使用学长库中现有的三轴陀螺仪静态零偏参数。
     * accel_spi 和 gyro_spi 是 BMI088 的底层通信依赖。
     */
    bmi088.emplace(bmi088Config::Config{
        .accel_spi = accel_spi,
        .gyro_spi = gyro_spi,
    });

    if (bmi088->Init() != HAL_OK)
    {
        Error_Handler();
    }

    InitLpf();

    quaternion_ekf.emplace(quaternion_config);

    g_imu_ekf_status =
        static_cast<int32_t>(quaternion_ekf->Receive().status);

    if (g_imu_ekf_status != static_cast<int32_t>(ARM_MATH_SUCCESS))
    {
        Error_Handler();
    }

    last_tick_ms = HAL_GetTick();

    //统计零偏用的
    StartGyroCalibration();
    //统计零偏用的
}

/**
 * @brief 更新一次 IMU 数据和姿态解算。
 */
void Imu_AppUpdate(void)
{
    const uint32_t now_tick_ms = HAL_GetTick();
    const uint32_t elapsed_ms = now_tick_ms - last_tick_ms;


    if (elapsed_ms == 0U)
    {
        return;
    }

    last_tick_ms = now_tick_ms;
    g_imu_dt_s = static_cast<float>(elapsed_ms) * 0.001f;

    bmi088->Update();
    const auto sensor = bmi088->Receive();

    g_imu_accel_m_s2[0] = sensor.x_accel;
    g_imu_accel_m_s2[1] = sensor.y_accel;
    g_imu_accel_m_s2[2] = sensor.z_accel;

    g_imu_gyro_rad_s[0] = sensor.x_gyro;
    g_imu_gyro_rad_s[1] = sensor.y_gyro;
    g_imu_gyro_rad_s[2] = sensor.z_gyro;

    g_imu_temperature_deg_c = sensor.temperature;

    //统计零偏用的
    UpdateGyroCalibration(sensor);
    //统计零偏用的
    const bool calibration_done =
        g_imu_gyro_calibration_done != 0U;

    const float gyro_x_corrected =
        sensor.x_gyro -
        (calibration_done ? g_imu_gyro_bias_mean_rad_s[0] : 0.0f);

    const float gyro_y_corrected =
        sensor.y_gyro -
        (calibration_done ? g_imu_gyro_bias_mean_rad_s[1] : 0.0f);

    const float gyro_z_corrected =
        sensor.z_gyro -
        (calibration_done ? g_imu_gyro_bias_mean_rad_s[2] : 0.0f);

    g_imu_gyro_corrected_rad_s[0] = gyro_x_corrected;
    g_imu_gyro_corrected_rad_s[1] = gyro_y_corrected;
    g_imu_gyro_corrected_rad_s[2] = gyro_z_corrected;


    const float accel_x_lpf =
        Lpf2_Update(&accel_lpf[0], sensor.x_accel);
    const float accel_y_lpf =
        Lpf2_Update(&accel_lpf[1], sensor.y_accel);
    const float accel_z_lpf =
        Lpf2_Update(&accel_lpf[2], sensor.z_accel);
    const float gyro_x_lpf =
        Lpf2_Update(&gyro_lpf[0], gyro_x_corrected);
    const float gyro_y_lpf =
        Lpf2_Update(&gyro_lpf[1], gyro_y_corrected);
    const float gyro_z_lpf =
        Lpf2_Update(&gyro_lpf[2], gyro_z_corrected);

    g_imu_accel_lpf_m_s2[0] = accel_x_lpf;
    g_imu_accel_lpf_m_s2[1] = accel_y_lpf;
    g_imu_accel_lpf_m_s2[2] = accel_z_lpf;
    g_imu_gyro_lpf_rad_s[0] = gyro_x_lpf;
    g_imu_gyro_lpf_rad_s[1] = gyro_y_lpf;
    g_imu_gyro_lpf_rad_s[2] = gyro_z_lpf;


    const quaternionInputType input{
        .gyro = {
            gyro_x_lpf,
            gyro_y_lpf,
            gyro_z_lpf,
        },
        .accel = {
            accel_x_lpf,
            accel_y_lpf,
            accel_z_lpf,
        },
        .dt = g_imu_dt_s,
    };

    quaternion_ekf->Update(input);
    const auto &output = quaternion_ekf->Receive();

    g_imu_ekf_status = static_cast<int32_t>(output.status);

    if (output.status == ARM_MATH_SUCCESS)
    {
        g_imu_euler_rad[0] = output.eulerAngle[0]; /* yaw */
        g_imu_euler_rad[1] = output.eulerAngle[1]; /* roll */
        g_imu_euler_rad[2] = output.eulerAngle[2]; /* pitch */
    }

    /*
     * JustFloat 通道顺序：
     * 0: 原始 accel_x，单位 m/s^2
     * 1: 滤波 accel_x，单位 m/s^2
     * 2: 原始 accel_y，单位 m/s^2
     * 3: 滤波 accel_y，单位 m/s^2
     * 4: 原始 accel_z，单位 m/s^2
     * 5: 滤波 accel_z，单位 m/s^2
     * 6: 原始 gyro_z，单位 rad/s
     * 7: 滤波 gyro_z，单位 rad/s
     */
    // const float vofa_channels[8]{
    //     g_imu_accel_m_s2[0],
    //     g_imu_accel_lpf_m_s2[0],
    //     g_imu_accel_m_s2[1],
    //     g_imu_accel_lpf_m_s2[1],
    //     g_imu_accel_m_s2[2],
    //     g_imu_accel_lpf_m_s2[2],
    //     g_imu_gyro_rad_s[2],
    //     g_imu_gyro_lpf_rad_s[2],
    // };

    const float vofa_channels[10]{
        // g_imu_gyro_rad_s[0],
        // g_imu_gyro_lpf_rad_s[0],
        //
        // g_imu_gyro_rad_s[1],
        // g_imu_gyro_lpf_rad_s[1],
        //
        // g_imu_gyro_rad_s[2],
        // g_imu_gyro_lpf_rad_s[2],

        g_imu_accel_m_s2[0],
        g_imu_accel_lpf_m_s2[0],
        g_imu_accel_m_s2[1],
        g_imu_accel_lpf_m_s2[1],
        g_imu_accel_m_s2[2],
        g_imu_accel_lpf_m_s2[2],

        g_imu_euler_rad[0],
        g_imu_euler_rad[1],
        g_imu_euler_rad[2],
        static_cast<float>(g_imu_gyro_calibration_done),
    };

    (void)VofaJustFloat_Send(&huart2, vofa_channels, 10U);
}