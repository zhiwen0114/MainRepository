#ifndef QUATERNION_HPP
#define QUATERNION_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>

#include "kalmanFilter.hpp"
#include "quaternionConfig.hpp"

extern "C"
{
#include "arm_math.h"
}

/**
 * @brief 四元数 EKF 姿态解算模块.
 *
 * 当前模型保持旧模块的 6 状态:
 * q0, q1, q2, q3, gyro_x_deviate, gyro_y_deviate.
 */
class quaternion
{
public:
	using Config	 = quaternionConfig::Config;	 // 初始化配置类型.
	using Attribute	 = quaternionConfig::Attribute;	 // 持久属性类型.
	using Input		 = quaternionConfig::Input;		 // 单次更新输入类型.
	using Output	 = quaternionConfig::Output;	 // 输出类型.
	using Dependency = quaternionConfig::Dependency; // 运行时依赖项类型.

private:
	/**
	 * @brief 单个 Quaternion EKF 实例的持久对象.
	 */
	struct Instance
	{
		Attribute attribute{};	 // 构造配置的持久副本.
		Output output{};		 // 最近一次姿态解算输出.
		Dependency dependency{}; // EKF 中间量和 KalmanFilter 依赖.
	};

	static constexpr float _gravityAccel	   = 9.7914f;	 // 本车使用的重力加速度标定值.
	static constexpr float _chiSquareThreshold = 1e-8f;		 // 卡方检测阈值.
	static constexpr float _halfPi			   = 1.5707963f; // pi / 2, 用于缩放零漂增益.

	Instance _instance{};

	/**
	 * @brief EKF 后验更新失败时回退到先验状态.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _fallbackToPriori(const kalmanFilterConfig::Attribute &attribute,
								  kalmanFilterConfig::Dependency &kalman_dependency)
	{
		// 后验状态异常时, 使用本拍先验状态作为输出状态.
		if (kalman_dependency.data.xhat != nullptr && kalman_dependency.data.xhatminus != nullptr)
			std::memcpy(kalman_dependency.data.xhat, kalman_dependency.data.xhatminus, sizeof(float) * attribute.xhat_size);

		// 后验协方差异常时, 使用本拍先验协方差作为输出协方差.
		if (kalman_dependency.data.p != nullptr && kalman_dependency.data.pminus != nullptr)
			std::memcpy(kalman_dependency.data.p, kalman_dependency.data.pminus, sizeof(float) * attribute.xhat_size * attribute.xhat_size);
	}

	/**
	 * @brief KalmanFilter user_function[0], 写入 Quaternion EKF 的初始状态和本拍模型参数.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _kalmanInputUpdate([[maybe_unused]] const kalmanFilterConfig::Attribute &kalman_attribute,
								   kalmanFilterConfig::Dependency &kalman_dependency)
	{
		auto *quaternion_instance = static_cast<quaternion *>(kalman_dependency.user_context);
		if (quaternion_instance == nullptr)
		{
			kalman_dependency.status = ARM_MATH_ARGUMENT_ERROR;
			return;
		}

		auto &attribute	 = quaternion_instance->_instance.attribute;
		auto &dependency = quaternion_instance->_instance.dependency;

		// 首次更新前写入 Quaternion EKF 的初始状态和协方差.
		if (!dependency.kalman_initialized)
		{
			// 初始化卡方检测状态.
			kalman_dependency.chi_square_test.test_flag = false;
			kalman_dependency.chi_square_test.result	= false;
			kalman_dependency.chi_square_test.threshold = _chiSquareThreshold;
			kalman_dependency.chi_square_test.count		= 0;

			// 初始化后验状态, q0 = 1 表示单位四元数.
			kalman_dependency.data.xhat[0] = 1.0f;
			kalman_dependency.data.xhat[1] = 0.0f;
			kalman_dependency.data.xhat[2] = 0.0f;
			kalman_dependency.data.xhat[3] = 0.0f;

			// 拷贝误差协方差矩阵 P 初值.
			std::memcpy(kalman_dependency.data.p,
						attribute.priori_covariance_matrix.data(),
						sizeof(float) * attribute.priori_covariance_matrix.size());

			dependency.kalman_initialized = true;
		}

		quaternion_instance->_updateStateTransitionMatrix(kalman_dependency);

		// 低角速度且加速度接近重力时, 允许卡方检测累计静止可信状态.
		kalman_dependency.chi_square_test.test_flag =
			dependency.gyro_norm < 0.3f && dependency.accel_norm > (_gravityAccel - 0.5f) &&
			dependency.accel_norm < (_gravityAccel + 0.5f);

		// 更新过程噪声 Q, 四元数 4 个状态使用 quatProcessNoise.
		kalman_dependency.data.q[0]	 = attribute.quat_process_noise * kalman_dependency.dt;
		kalman_dependency.data.q[7]	 = attribute.quat_process_noise * kalman_dependency.dt;
		kalman_dependency.data.q[14] = attribute.quat_process_noise * kalman_dependency.dt;
		kalman_dependency.data.q[21] = attribute.quat_process_noise * kalman_dependency.dt;

		// 更新过程噪声 Q, gyro_x_bias 和 gyro_y_bias 使用 gyroDeviateProcessNoise.
		kalman_dependency.data.q[28] = attribute.gyro_deviate_process_noise * kalman_dependency.dt;
		kalman_dependency.data.q[35] = attribute.gyro_deviate_process_noise * kalman_dependency.dt;

		// 更新观测噪声 R, 三轴加速度观测使用同一噪声参数.
		kalman_dependency.data.r[0] = attribute.accel_measure_noise;
		kalman_dependency.data.r[4] = attribute.accel_measure_noise;
		kalman_dependency.data.r[8] = attribute.accel_measure_noise;
	}

	/**
	 * @brief KalmanFilter user_function[1], 归一化先验四元数并更新 A 矩阵零漂项.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _kalmanAUpdate(const kalmanFilterConfig::Attribute &attribute,
							   kalmanFilterConfig::Dependency &kalman_dependency)
	{
		// 四元数模长非法或非正时不参与归一化, 避免 NaN 进入 EKF.
		const auto calculate_inv_sqrt = [](const float norm_square)
		{
			if ((!std::isfinite(norm_square)) || norm_square <= 0.0f)
				return 0.0f;

			return 1.0f / sqrtf(norm_square);
		};

		// 计算先验四元数模长平方, 用于归一化 xhatminus[0..3].
		const float quatNormSquare =
			kalman_dependency.data.xhatminus[0] * kalman_dependency.data.xhatminus[0] + kalman_dependency.data.xhatminus[1] * kalman_dependency.data.xhatminus[1] +
			kalman_dependency.data.xhatminus[2] * kalman_dependency.data.xhatminus[2] + kalman_dependency.data.xhatminus[3] * kalman_dependency.data.xhatminus[3];

		const float quatInvNorm = calculate_inv_sqrt(quatNormSquare);
		if (quatInvNorm <= 0.0f)
		{
			// 四元数非法时回到单位四元数, 避免异常状态继续传播.
			kalman_dependency.data.xhatminus[0] = 1.0f;
			kalman_dependency.data.xhatminus[1] = 0.0f;
			kalman_dependency.data.xhatminus[2] = 0.0f;
			kalman_dependency.data.xhatminus[3] = 0.0f;
		}
		else
		{
			kalman_dependency.data.xhatminus[0] *= quatInvNorm;
			kalman_dependency.data.xhatminus[1] *= quatInvNorm;
			kalman_dependency.data.xhatminus[2] *= quatInvNorm;
			kalman_dependency.data.xhatminus[3] *= quatInvNorm;
		}

		// 这里的 bias 雅可比只参与后续 Pminus 更新.
		// 名义状态预测已在 Update() 中使用 gyro - gyroDeviate, 不在 A * xhat 中重复叠加 bias.
		kalman_dependency.data.a[4] = 0.5f * kalman_dependency.data.xhatminus[1] * kalman_dependency.dt;
		kalman_dependency.data.a[5] = 0.5f * kalman_dependency.data.xhatminus[2] * kalman_dependency.dt;

		kalman_dependency.data.a[10] = -0.5f * kalman_dependency.data.xhatminus[0] * kalman_dependency.dt;
		kalman_dependency.data.a[11] = 0.5f * kalman_dependency.data.xhatminus[3] * kalman_dependency.dt;

		kalman_dependency.data.a[16] = -0.5f * kalman_dependency.data.xhatminus[3] * kalman_dependency.dt;
		kalman_dependency.data.a[17] = -0.5f * kalman_dependency.data.xhatminus[0] * kalman_dependency.dt;

		kalman_dependency.data.a[22] = 0.5f * kalman_dependency.data.xhatminus[2] * kalman_dependency.dt;
		kalman_dependency.data.a[23] = -0.5f * kalman_dependency.data.xhatminus[1] * kalman_dependency.dt;

		// 限制零漂协方差, 防止长时间异常观测导致 P 发散.
		kalman_dependency.data.p[28] = std::clamp(kalman_dependency.data.p[28], -10000.0f, 10000.0f);
		kalman_dependency.data.p[35] = std::clamp(kalman_dependency.data.p[35], -10000.0f, 10000.0f);
	}

	/**
	 * @brief KalmanFilter user_function[2], 根据先验四元数更新观测矩阵 H.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _kalmanHUpdate(const kalmanFilterConfig::Attribute &attribute,
							   kalmanFilterConfig::Dependency &kalman_dependency)
	{
		// 每拍重新生成 H, 先清零避免上次非零项残留.
		std::memset(kalman_dependency.data.h, 0, sizeof(float) * attribute.z_size * attribute.xhat_size);

		// 第一行, 加速度 x 轴观测对四元数状态的偏导.
		kalman_dependency.data.h[0] = -2.0f * kalman_dependency.data.xhatminus[2];
		kalman_dependency.data.h[1] = 2.0f * kalman_dependency.data.xhatminus[3];
		kalman_dependency.data.h[2] = -2.0f * kalman_dependency.data.xhatminus[0];
		kalman_dependency.data.h[3] = 2.0f * kalman_dependency.data.xhatminus[1];

		// 第二行, 加速度 y 轴观测对四元数状态的偏导.
		kalman_dependency.data.h[6] = 2.0f * kalman_dependency.data.xhatminus[1];
		kalman_dependency.data.h[7] = 2.0f * kalman_dependency.data.xhatminus[0];
		kalman_dependency.data.h[8] = 2.0f * kalman_dependency.data.xhatminus[3];
		kalman_dependency.data.h[9] = 2.0f * kalman_dependency.data.xhatminus[2];

		// 第三行, 加速度 z 轴观测对四元数状态的偏导.
		kalman_dependency.data.h[12] = 2.0f * kalman_dependency.data.xhatminus[0];
		kalman_dependency.data.h[13] = -2.0f * kalman_dependency.data.xhatminus[1];
		kalman_dependency.data.h[14] = -2.0f * kalman_dependency.data.xhatminus[2];
		kalman_dependency.data.h[15] = 2.0f * kalman_dependency.data.xhatminus[3];
	}

	/**
	 * @brief 执行卡方检测并按旧模块逻辑决定是否跳过后续协方差更新.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 * @return true 表示本次使用先验结果并提前返回.
	 */
	static bool _chiSquareTest([[maybe_unused]] const kalmanFilterConfig::Attribute &attribute,
							   kalmanFilterConfig::Dependency &kalman_dependency)
	{
		// cache_matrix[0] = inverse(H * Pminus * HT + R) * residual.
		kalman_dependency.mat.cache_matrix[0].numRows = kalman_dependency.mat.cache_matrix[1].numRows;
		kalman_dependency.mat.cache_matrix[0].numCols = 1;
		kalman_dependency.status					  = arm_mat_mult_f32(&kalman_dependency.mat.cache_matrix[1], &kalman_dependency.mat.cache_vector[1], &kalman_dependency.mat.cache_matrix[0]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return false;

		// cache_vector[0] = residual'.
		kalman_dependency.mat.cache_vector[0].numRows = 1;
		kalman_dependency.mat.cache_vector[0].numCols = kalman_dependency.mat.cache_vector[1].numRows;
		kalman_dependency.status					  = arm_mat_trans_f32(&kalman_dependency.mat.cache_vector[1], &kalman_dependency.mat.cache_vector[0]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return false;

		// chi_square = residual' * inverse(H * Pminus * HT + R) * residual.
		kalman_dependency.status = arm_mat_mult_f32(&kalman_dependency.mat.cache_vector[0],
													&kalman_dependency.mat.cache_matrix[0],
													&kalman_dependency.chi_square_test.chi_square_matrix);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return false;

		// 残差足够小时认为当前加速度观测可信, 进入卡方检测可信状态.
		if (kalman_dependency.chi_square_test.chi_square_data[0] < 0.5f * kalman_dependency.chi_square_test.threshold)
			kalman_dependency.chi_square_test.result = true;

		if (kalman_dependency.chi_square_test.chi_square_data[0] > kalman_dependency.chi_square_test.threshold && kalman_dependency.chi_square_test.result)
		{
			// 静止或低动态条件下连续超阈值才累计异常次数.
			if (kalman_dependency.chi_square_test.test_flag)
				kalman_dependency.chi_square_test.count++;
			else
				kalman_dependency.chi_square_test.count = 0;

			if (kalman_dependency.chi_square_test.count > 50)
			{
				// 连续异常超过阈值后退出可信状态, 恢复完整增益和标准 P 更新.
				kalman_dependency.chi_square_test.result  = false;
				kalman_dependency.data.cache_vector[0][0] = 1.0f;
				kalman_dependency.skip_step[4]			  = false;
			}
			else
			{
				// 短时异常时使用先验状态和先验协方差, 跳过本拍 P 更新.
				_fallbackToPriori(attribute, kalman_dependency);

				kalman_dependency.skip_step[4] = true;
				return true;
			}
		}
		else
		{
			// 接近阈值时降低本拍增益, 残差越大, 增益缩放越小.
			if (kalman_dependency.chi_square_test.chi_square_data[0] > 0.1f * kalman_dependency.chi_square_test.threshold &&
				kalman_dependency.chi_square_test.result)
			{
				kalman_dependency.data.cache_vector[0][0] = (kalman_dependency.chi_square_test.threshold - kalman_dependency.chi_square_test.chi_square_data[0]) /
															(0.9f * kalman_dependency.chi_square_test.threshold);
			}
			else
			{
				// 残差较小时使用完整 Kalman 增益.
				kalman_dependency.data.cache_vector[0][0] = 1.0f;
			}

			// 本拍未进入连续异常, 清零异常计数并允许 P 更新.
			kalman_dependency.chi_square_test.count = 0;
			kalman_dependency.skip_step[4]			= false;
		}

		return false;
	}

	/**
	 * @brief KalmanFilter user_function[3], 自定义后验状态更新.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _kalmanXhatUpdate(const kalmanFilterConfig::Attribute &attribute,
								  kalmanFilterConfig::Dependency &kalman_dependency)
	{
		// 四元数模长非法或非正时不参与归一化, 避免 NaN 进入 EKF.
		const auto calculate_inv_sqrt = [](const float norm_square)
		{
			if ((!std::isfinite(norm_square)) || norm_square <= 0.0f)
				return 0.0f;

			return 1.0f / sqrtf(norm_square);
		};

		// HT = H^T.
		kalman_dependency.status = arm_mat_trans_f32(&kalman_dependency.mat.h, &kalman_dependency.mat.ht);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// cache_matrix[0] = H * Pminus.
		kalman_dependency.mat.cache_matrix[0].numRows = kalman_dependency.mat.h.numRows;
		kalman_dependency.mat.cache_matrix[0].numCols = kalman_dependency.mat.pminus.numCols;
		kalman_dependency.status					  = arm_mat_mult_f32(&kalman_dependency.mat.h, &kalman_dependency.mat.pminus, &kalman_dependency.mat.cache_matrix[0]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// cache_matrix[1] = H * Pminus * HT.
		kalman_dependency.mat.cache_matrix[1].numRows = kalman_dependency.mat.cache_matrix[0].numRows;
		kalman_dependency.mat.cache_matrix[1].numCols = kalman_dependency.mat.ht.numCols;
		kalman_dependency.status					  = arm_mat_mult_f32(&kalman_dependency.mat.cache_matrix[0], &kalman_dependency.mat.ht, &kalman_dependency.mat.cache_matrix[1]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// k_denominator = H * Pminus * HT + R.
		kalman_dependency.mat.k_denominator.numRows = kalman_dependency.mat.r.numRows;
		kalman_dependency.mat.k_denominator.numCols = kalman_dependency.mat.r.numCols;
		kalman_dependency.status					= arm_mat_add_f32(&kalman_dependency.mat.cache_matrix[1], &kalman_dependency.mat.r, &kalman_dependency.mat.k_denominator);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// cache_matrix[1] = inverse(k_denominator), 后续复用为增益分母逆矩阵.
		kalman_dependency.status = arm_mat_inverse_f32(&kalman_dependency.mat.k_denominator, &kalman_dependency.mat.cache_matrix[1]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
		{
			_fallbackToPriori(attribute, kalman_dependency);
			return;
		}

		// cache_vector[0] = h(xhatminus), 即由先验四元数预测出的重力方向.
		kalman_dependency.mat.cache_vector[0].numRows = kalman_dependency.mat.h.numRows;
		kalman_dependency.mat.cache_vector[0].numCols = 1;
		kalman_dependency.data.cache_vector[0][0] =
			2.0f * (kalman_dependency.data.xhatminus[1] * kalman_dependency.data.xhatminus[3] - kalman_dependency.data.xhatminus[0] * kalman_dependency.data.xhatminus[2]);
		kalman_dependency.data.cache_vector[0][1] =
			2.0f * (kalman_dependency.data.xhatminus[0] * kalman_dependency.data.xhatminus[1] + kalman_dependency.data.xhatminus[2] * kalman_dependency.data.xhatminus[3]);
		kalman_dependency.data.cache_vector[0][2] =
			kalman_dependency.data.xhatminus[0] * kalman_dependency.data.xhatminus[0] - kalman_dependency.data.xhatminus[1] * kalman_dependency.data.xhatminus[1] -
			kalman_dependency.data.xhatminus[2] * kalman_dependency.data.xhatminus[2] + kalman_dependency.data.xhatminus[3] * kalman_dependency.data.xhatminus[3];

		// 计算各轴方向与重力方向的夹角, 用于缩放零漂状态对应的 Kalman 增益.
		std::array<float, 3> orientationCosine{};
		for (uint8_t i = 0; i < 3; i++)
			orientationCosine[i] = acosf(std::clamp(fabsf(kalman_dependency.data.cache_vector[0][i]), -1.0f, 1.0f));

		// cache_vector[1] = z - h(xhatminus), 即归一化加速度观测和预测重力方向的残差.
		kalman_dependency.mat.cache_vector[1].numRows = kalman_dependency.mat.z.numRows;
		kalman_dependency.mat.cache_vector[1].numCols = 1;
		kalman_dependency.status					  = arm_mat_sub_f32(&kalman_dependency.mat.z, &kalman_dependency.mat.cache_vector[0], &kalman_dependency.mat.cache_vector[1]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// 卡方检测判定本拍是否采用先验状态并跳过后续自定义更新.
		if (_chiSquareTest(attribute, kalman_dependency))
			return;

		// cache_matrix[0] = Pminus * HT.
		kalman_dependency.mat.cache_matrix[0].numRows = kalman_dependency.mat.pminus.numRows;
		kalman_dependency.mat.cache_matrix[0].numCols = kalman_dependency.mat.ht.numCols;
		kalman_dependency.status					  = arm_mat_mult_f32(&kalman_dependency.mat.pminus, &kalman_dependency.mat.ht, &kalman_dependency.mat.cache_matrix[0]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// K = Pminus * HT * inverse(H * Pminus * HT + R).
		kalman_dependency.status = arm_mat_mult_f32(&kalman_dependency.mat.cache_matrix[0], &kalman_dependency.mat.cache_matrix[1], &kalman_dependency.mat.k);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// 按卡方检测结果缩放所有 Kalman 增益.
		for (uint8_t i = 0; i < kalman_dependency.mat.k.numCols * kalman_dependency.mat.k.numRows; i++)
			kalman_dependency.data.k[i] *= kalman_dependency.data.cache_vector[0][0];

		// 根据姿态方向缩放 gyro_x_bias 和 gyro_y_bias 的增益.
		for (uint8_t i = 4; i < 6; i++)
		{
			for (uint8_t j = 0; j < 3; j++)
				kalman_dependency.data.k[i * 3 + j] *= orientationCosine[i - 4] / _halfPi;
		}

		// cache_vector[0] = K * residual, 得到状态修正量.
		kalman_dependency.mat.cache_vector[0].numRows = kalman_dependency.mat.k.numRows;
		kalman_dependency.mat.cache_vector[0].numCols = 1;
		kalman_dependency.status					  = arm_mat_mult_f32(&kalman_dependency.mat.k, &kalman_dependency.mat.cache_vector[1], &kalman_dependency.mat.cache_vector[0]);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		if (kalman_dependency.chi_square_test.result)
		{
			// 卡方可信状态下限制零漂单拍修正量, 防止零漂估计突变.
			kalman_dependency.data.cache_vector[0][4] = std::clamp(kalman_dependency.data.cache_vector[0][4], -1e-2f * kalman_dependency.dt, 1e-2f * kalman_dependency.dt);
			kalman_dependency.data.cache_vector[0][5] = std::clamp(kalman_dependency.data.cache_vector[0][5], -1e-2f * kalman_dependency.dt, 1e-2f * kalman_dependency.dt);
		}

		// 保持旧模块行为, 不使用加速度观测直接修正 q3.
		kalman_dependency.data.cache_vector[0][3] = 0.0f;

		// xhat = xhatminus + K * residual, 使用自定义后验更新替代标准 Kalman 步骤.
		kalman_dependency.status = arm_mat_add_f32(&kalman_dependency.mat.xhatminus, &kalman_dependency.mat.cache_vector[0], &kalman_dependency.mat.xhat);
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// 后验四元数归一化, 保证本拍输出和下一拍预测都使用单位四元数.
		const float quatNormSquare =
			kalman_dependency.data.xhat[0] * kalman_dependency.data.xhat[0] + kalman_dependency.data.xhat[1] * kalman_dependency.data.xhat[1] +
			kalman_dependency.data.xhat[2] * kalman_dependency.data.xhat[2] + kalman_dependency.data.xhat[3] * kalman_dependency.data.xhat[3];

		const float quatInvNorm = calculate_inv_sqrt(quatNormSquare);
		if (quatInvNorm <= 0.0f)
		{
			_fallbackToPriori(attribute, kalman_dependency);
			kalman_dependency.skip_step[4] = true;
			return;
		}

		kalman_dependency.data.xhat[0] *= quatInvNorm;
		kalman_dependency.data.xhat[1] *= quatInvNorm;
		kalman_dependency.data.xhat[2] *= quatInvNorm;
		kalman_dependency.data.xhat[3] *= quatInvNorm;
	}

	/**
	 * @brief 根据当前角速度更新状态转移矩阵 A.
	 */
	void _updateStateTransitionMatrix(kalmanFilterConfig::Dependency &kalman_dependency) const
	{
		// 每拍先恢复 A 矩阵初值, 避免上一拍角速度项残留.
		std::memcpy(kalman_dependency.data.a,
					_instance.attribute.state_transition_matrix.data(),
					sizeof(float) * _instance.attribute.state_transition_matrix.size());

		// 第一行, q0 对 q1, q2, q3 的状态转移项.
		kalman_dependency.data.a[1] = -_instance.dependency.half_gyro_dt[0];
		kalman_dependency.data.a[2] = -_instance.dependency.half_gyro_dt[1];
		kalman_dependency.data.a[3] = -_instance.dependency.half_gyro_dt[2];

		// 第二行, q1 对 q0, q2, q3 的状态转移项.
		kalman_dependency.data.a[6] = _instance.dependency.half_gyro_dt[0];
		kalman_dependency.data.a[8] = _instance.dependency.half_gyro_dt[2];
		kalman_dependency.data.a[9] = -_instance.dependency.half_gyro_dt[1];

		// 第三行, q2 对 q0, q1, q3 的状态转移项.
		kalman_dependency.data.a[12] = _instance.dependency.half_gyro_dt[1];
		kalman_dependency.data.a[13] = -_instance.dependency.half_gyro_dt[2];
		kalman_dependency.data.a[15] = _instance.dependency.half_gyro_dt[0];

		// 第四行, q3 对 q0, q1, q2 的状态转移项.
		kalman_dependency.data.a[18] = _instance.dependency.half_gyro_dt[2];
		kalman_dependency.data.a[19] = _instance.dependency.half_gyro_dt[1];
		kalman_dependency.data.a[20] = -_instance.dependency.half_gyro_dt[0];
	}

	/**
	 * @brief 对陀螺仪零漂协方差应用渐消因子.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	void _applyGyroDeviateFading(kalmanFilterConfig::Dependency &kalman_dependency) const
	{
		// 矩阵运算异常时不继续修改协方差, 避免错误状态扩散到下一拍.
		if (kalman_dependency.status != ARM_MATH_SUCCESS)
			return;

		// 本拍卡方拒绝时 skip_step[4] 为 true, 此时应保持仅预测结果, 不做渐消.
		if (kalman_dependency.skip_step[4])
			return;

		// 协方差缓冲区异常时直接退出, 防止空指针访问.
		if (kalman_dependency.data.p == nullptr)
			return;

		const float lambda = _instance.attribute.gyro_deviate_fading_factor;

		// lambda 在构造函数中已钳位到 (0, 1], 1 表示关闭渐消.
		if (lambda >= 1.0f)
			return;

		// 只放大 x, y 轴零漂协方差, 不影响四元数姿态协方差.
		kalman_dependency.data.p[28] /= lambda;
		kalman_dependency.data.p[35] /= lambda;
	}

	/**
	 * @brief KalmanFilter user_function[6], 在本拍滤波完成后应用零漂协方差渐消.
	 * @param attribute KalmanFilter 持久属性.
	 * @param kalman_dependency KalmanFilter 运行时依赖项.
	 */
	static void _kalmanPostUpdate([[maybe_unused]] const kalmanFilterConfig::Attribute &attribute,
								  kalmanFilterConfig::Dependency &kalman_dependency)
	{
		auto *quaternion_instance = static_cast<quaternion *>(kalman_dependency.user_context);
		if (quaternion_instance == nullptr)
		{
			kalman_dependency.status = ARM_MATH_ARGUMENT_ERROR;
			return;
		}

		quaternion_instance->_applyGyroDeviateFading(kalman_dependency);
	}

	/**
	 * @brief 根据 EKF 后验状态更新对外输出.
	 * @param res EKF 后验状态范围.
	 */
	void _updateOutput(const std::span<const float> res)
	{
		if (res.size() < 6U)
			return;

		// 拷贝四元数输出, 顺序为 q0, q1, q2, q3.
		for (uint8_t i = 0; i < 4; i++)
			_instance.output.quat[i] = res[i];

		// 拷贝陀螺仪零漂估计, 当前模型只估计 x, y 轴, z 轴保持为 0.
		_instance.output.gyroDeviate[0] = res[4];
		_instance.output.gyroDeviate[1] = res[5];
		_instance.output.gyroDeviate[2] = 0.0f;

		// eulerAngle[0] 保持旧 INS 对外语义, 下游作为 yaw 使用.
		_instance.output.eulerAngle[0] =
			atan2f(2.0f * (_instance.output.quat[0] * _instance.output.quat[3] + _instance.output.quat[1] * _instance.output.quat[2]),
				   1.0f - 2.0f * (_instance.output.quat[2] * _instance.output.quat[2] + _instance.output.quat[3] * _instance.output.quat[3]));

		// asinf 入参限幅到 [-1, 1], 避免浮点误差导致 NaN.
		const float pitchSin =
			std::clamp(2.0f * (_instance.output.quat[0] * _instance.output.quat[2]) - 2.0f * (_instance.output.quat[1] * _instance.output.quat[3]), -1.0f, 1.0f);

		// eulerAngle[1] 保持旧 INS 对外语义, 下游作为 roll 使用.
		_instance.output.eulerAngle[1] = asinf(pitchSin);

		// eulerAngle[2] 保持旧 INS 对外语义, 下游作为 pitch 使用.
		_instance.output.eulerAngle[2] =
			atan2f(2.0f * (_instance.output.quat[0] * _instance.output.quat[1] + _instance.output.quat[2] * _instance.output.quat[3]),
				   1.0f - 2.0f * (_instance.output.quat[1] * _instance.output.quat[1] + _instance.output.quat[2] * _instance.output.quat[2]));
	}

public:
	/**
	 * @brief 构造四元数 EKF.
	 * @param config_instance 四元数 EKF 初始化配置.
	 */
	explicit quaternion(const Config &config_instance)
	{
		// 对外输出初始四元数置为单位四元数.
		_instance.output.quat[0] = 1.0f;

		// 保存 EKF 配置, 后续运行不再依赖外部 Config 生命周期.
		_instance.attribute.quat_process_noise		   = config_instance.quatProcessNoise;
		_instance.attribute.gyro_deviate_process_noise = config_instance.gyroDeviateProcessNoise;
		_instance.attribute.accel_measure_noise		   = config_instance.accelMeasureNoise;
		_instance.attribute.gyro_deviate_fading_factor = config_instance.gyroDeviateFadingFactor;
		_instance.attribute.state_transition_matrix	   = config_instance.stateTransitionMatrix;
		_instance.attribute.priori_covariance_matrix   = config_instance.prioriCovarianceMatrix;

		// 渐消因子非法时关闭渐消, 大于 1 时钳到 1.
		if ((!std::isfinite(_instance.attribute.gyro_deviate_fading_factor)) ||
			_instance.attribute.gyro_deviate_fading_factor <= 0.0f ||
			_instance.attribute.gyro_deviate_fading_factor > 1.0f)
		{
			_instance.attribute.gyro_deviate_fading_factor = 1.0f;
		}

		// 当前 Quaternion EKF 固定为 6 状态, 无控制量, 3 维观测.
		kalmanFilterConfigType kalman_config{};
		kalman_config.xhat_size	   = 6;
		kalman_config.u_size	   = 0;
		kalman_config.z_size	   = 3;
		kalman_config.user_context = this;

		// 注册 Quaternion EKF 自定义步骤和标准步骤跳过标志.
		kalman_config.user_function[0] = _kalmanInputUpdate;
		kalman_config.user_function[1] = _kalmanAUpdate;
		kalman_config.user_function[2] = _kalmanHUpdate;
		kalman_config.user_function[3] = _kalmanXhatUpdate;
		kalman_config.user_function[6] = _kalmanPostUpdate;
		kalman_config.skip_step[2]	   = true;
		kalman_config.skip_step[3]	   = true;

		// 延迟构造 KalmanFilter, 便于外部用 optional 管理 Quaternion 生命周期.
		_instance.dependency.kalman.emplace(kalman_config);

		// KalmanFilter 初始化失败时保留默认输出, 通过 Receive().status 获取错误状态.
		_instance.output.status = _instance.dependency.kalman->Receive().status;
	}

	/**
	 * @brief 获取最近一次姿态解算输出.
	 * @return 最近一次姿态、零漂、欧拉角和运算状态.
	 */
	[[nodiscard]] const Output &Receive() const
	{
		return _instance.output;
	}

	/**
	 * @brief 更新四元数 EKF.
	 * @param input_instance 本次姿态解算输入.
	 */
	void Update(const Input &input_instance)
	{
		// 统一计算三维向量模长. 模长过小或非法时按 0 处理.
		const auto calculate_norm = [](const std::array<float, 3> &data)
		{
			const float norm_square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
			if ((!std::isfinite(norm_square)) || norm_square <= 1e-12f)
				return 0.0f;

			return sqrtf(norm_square);
		};

		// KalmanFilter 未成功构造时保持上一拍输出.
		if (!_instance.dependency.kalman.has_value())
		{
			_instance.output.status = ARM_MATH_ARGUMENT_ERROR;
			return;
		}

		// dt 非法时跳过本拍更新, 避免状态转移矩阵出现异常.
		if ((!std::isfinite(input_instance.dt)) || input_instance.dt <= 0.0f)
			return;

		// 输入中任意一轴出现 NaN 或 Inf 时跳过本拍更新.
		for (uint8_t i = 0; i < 3; i++)
		{
			if ((!std::isfinite(input_instance.gyro[i])) || (!std::isfinite(input_instance.accel[i])))
				return;
		}

		auto &dependency = _instance.dependency;
		auto &output	 = _instance.output;
		auto &kalman	 = *dependency.kalman;

		// 使用上一拍估计的零漂修正陀螺仪输入.
		dependency.gyro[0] = input_instance.gyro[0] - output.gyroDeviate[0];
		dependency.gyro[1] = input_instance.gyro[1] - output.gyroDeviate[1];
		dependency.gyro[2] = input_instance.gyro[2] - output.gyroDeviate[2];

		// 记录角速度模长. 模长过小或非法时按 0 处理, 防止噪声参与静止判定.
		dependency.gyro_norm = calculate_norm(dependency.gyro);

		// 生成四元数状态转移矩阵中的 0.5f * gyro * dt 项.
		for (uint8_t i = 0; i < 3; i++)
			dependency.half_gyro_dt[i] = 0.5f * dependency.gyro[i] * input_instance.dt;

		// 更新加速度输入并检查模长.
		dependency.accel	  = input_instance.accel;
		dependency.accel_norm = calculate_norm(dependency.accel);
		if (dependency.accel_norm <= 0.0f)
			return;

		// 将加速度观测归一化为重力方向观测.
		const float accel_inv_norm = 1.0f / dependency.accel_norm;
		const std::array<float, 3> measured_vector{
			dependency.accel[0] * accel_inv_norm,
			dependency.accel[1] * accel_inv_norm,
			dependency.accel[2] * accel_inv_norm};

		// 执行 EKF 更新.
		const kalmanFilter::Input kalman_input{
			input_instance.dt,
			std::span<const float>(measured_vector),
			{}};
		kalman.Update(kalman_input);
		output.status = kalman.Receive().status;

		// 将 EKF 状态转换成 Quaternion 模块对外输出.
		_updateOutput(kalman.Receive().state);
	}
};

using quaternionType = quaternion;

#endif // QUATERNION_HPP
