#ifndef QUATERNION_CONFIG_HPP
#define QUATERNION_CONFIG_HPP

#include <array>
#include <optional>

#include "kalmanFilter.hpp"

/**
 * @brief 四元数 EKF 配置, 输入和输出数据定义.
 */
namespace quaternionConfig
{
	/**
	 * @brief 四元数 EKF 初始化配置.
	 */
	struct Config
	{
		float quatProcessNoise;		   // 四元数状态过程噪声, 写入 Q 矩阵 q0, q1, q2, q3 对角线.
		float gyroDeviateProcessNoise; // 陀螺仪零漂过程噪声, 写入 Q 矩阵 gyro_x_bias, gyro_y_bias 对角线.
		float accelMeasureNoise;	   // 加速度计观测噪声, 写入 R 矩阵三轴对角线.
		float gyroDeviateFadingFactor; // 陀螺仪零漂协方差渐消因子, 范围 (0, 1], 1 表示关闭渐消.

		std::array<float, 36> stateTransitionMatrix;  // 状态转移矩阵 A 初值, 6x6, 按行优先存储.
		std::array<float, 36> prioriCovarianceMatrix; // 先验误差协方差矩阵 P 初值, 6x6, 按行优先存储.
	};

	/**
	 * @brief 四元数 EKF 持久属性.
	 */
	struct Attribute
	{
		float quat_process_noise{};			// 四元数状态过程噪声.
		float gyro_deviate_process_noise{}; // 陀螺仪零漂过程噪声.
		float accel_measure_noise{};		// 加速度计观测噪声.
		float gyro_deviate_fading_factor{}; // 陀螺仪零漂协方差渐消因子.

		std::array<float, 36> state_transition_matrix{};  // 状态转移矩阵 A 初值.
		std::array<float, 36> priori_covariance_matrix{}; // 先验误差协方差矩阵 P 初值.
	};

	/**
	 * @brief 四元数 EKF 单次更新输入.
	 */
	struct Input
	{
		std::array<float, 3> gyro;	// 陀螺仪角速度, 顺序为 x, y, z.
		std::array<float, 3> accel; // 加速度计数据, 顺序为 x, y, z.
		float dt;					// 本次更新周期, 单位为 s, 非正值会跳过本拍更新.
	};

	/**
	 * @brief 四元数 EKF 姿态输出.
	 */
	struct Output
	{
		std::array<float, 4> quat;			 // 四元数, 顺序为 q0, q1, q2, q3.
		std::array<float, 3> gyroDeviate;	 // 陀螺仪零漂估计, 顺序为 x, y, z, 其中 z 轴固定为 0.
		std::array<float, 3> eulerAngle;	 // 欧拉角, 保持旧 INS 对外语义, 顺序为 yaw, roll, pitch, 单位为 rad.
		arm_status status{ARM_MATH_SUCCESS}; // 最近一次 Kalman 矩阵运算状态.
	};

	/**
	 * @brief 四元数 EKF 运行时依赖项.
	 */
	struct Dependency
	{
		std::array<float, 3> gyro{};		 // 扣除零漂后的陀螺仪角速度.
		std::array<float, 3> accel{};		 // 当前加速度计数据.
		std::array<float, 3> half_gyro_dt{}; // 0.5f * gyro * dt, 用于构造四元数状态转移项.

		float gyro_norm{};	// 扣除零漂后的陀螺仪角速度模长.
		float accel_norm{}; // 当前加速度计模长.

		bool kalman_initialized{}; // KalmanFilter 自定义初始状态是否已写入.

		std::optional<kalmanFilterType> kalman; // Quaternion EKF 使用的 KalmanFilter 实例.
	};
} // namespace quaternionConfig

using quaternionConfigType	   = quaternionConfig::Config;
using quaternionAttributeType  = quaternionConfig::Attribute;
using quaternionInputType	   = quaternionConfig::Input;
using quaternionOutputType	   = quaternionConfig::Output;
using quaternionDependencyType = quaternionConfig::Dependency;

#endif
