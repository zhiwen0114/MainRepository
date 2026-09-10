/**
 ******************************************************************************
 * @file    QuaternionEKF.c
 * @author  Xun Wei
 * @brief   六轴IMU四元数EKF实现
 * @note    保留原算法的六状态模型、卡方检验、自适应增益和X/Y零偏估计，
 *          完成静态内存、实例化、单位与机体坐标约定适配。
 ******************************************************************************
 */

#include "QuaternionEKF.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define QUATERNION_EKF_STATE_DIM 6U
#define QUATERNION_EKF_MEASUREMENT_DIM 3U
#define QUATERNION_EKF_RAD_TO_DEG 57.2957795131f
#define QUATERNION_EKF_DEG_TO_RAD 0.01745329252f
#define QUATERNION_EKF_NORM_EPSILON 1.0e-12f
#define QUATERNION_EKF_CHI_THRESHOLD 1.0e-8f
#define QUATERNION_EKF_HALF_PI_RAD 1.57079632679f

static const float quaternion_ekf_identity_f[36] = {
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};

static const float quaternion_ekf_initial_p[36] = {
    100000.0f, 0.1f, 0.1f, 0.1f, 0.1f, 0.1f,
    0.1f, 100000.0f, 0.1f, 0.1f, 0.1f, 0.1f,
    0.1f, 0.1f, 100000.0f, 0.1f, 0.1f, 0.1f,
    0.1f, 0.1f, 0.1f, 100000.0f, 0.1f, 0.1f,
    0.1f, 0.1f, 0.1f, 0.1f, 100.0f, 0.1f,
    0.1f, 0.1f, 0.1f, 0.1f, 0.1f, 100.0f};

static uint8_t QuaternionEKF_Normalize_State(float state[6]);
static void QuaternionEKF_Update_Euler_Output(QuaternionEKFInstance* instance);
static uint8_t QuaternionEKF_Update_Linearization(KalmanFilterInstance* filter);
static uint8_t QuaternionEKF_Set_Observation_Jacobian(KalmanFilterInstance* filter);
static uint8_t QuaternionEKF_Apply_Custom_Correction(KalmanFilterInstance* filter);

/**
 * @brief 将输入限制在指定闭区间
 */
static float QuaternionEKF_Clamp(float value, float minimum, float maximum)
{
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

/**
 * @brief 检查配置参数是否有限且满足取值约束
 */
static uint8_t QuaternionEKF_Is_Config_Valid(const QuaternionEKF_Init_Config_s* config)
{
    if ((config == NULL) || (!isfinite(config->process_noise_quaternion)) || (!isfinite(config->process_noise_gyro_bias)) || (!isfinite(config->measurement_noise_accel)) || (!isfinite(config->fading_factor)) || (!isfinite(config->accel_lpf_time_constant_s)) || (!isfinite(config->stable_gyro_max_rad_s)) || (!isfinite(config->stable_accel_min_g)) || (!isfinite(config->stable_accel_max_g)) || (!isfinite(config->dt_min_s)) || (!isfinite(config->dt_max_s)))
    {
        return 0U;
    }

    return ((config->process_noise_quaternion > 0.0f) && (config->process_noise_gyro_bias >= 0.0f) && (config->measurement_noise_accel > 0.0f) && (config->fading_factor > 0.0f) && (config->fading_factor <= 1.0f) && (config->accel_lpf_time_constant_s >= 0.0f) && ((config->level_accel_z_sign == 1) || (config->level_accel_z_sign == -1)) && (config->stable_gyro_max_rad_s > 0.0f) && (config->stable_accel_min_g > 0.0f) && (config->stable_accel_max_g > config->stable_accel_min_g) && (config->dt_min_s > 0.0f) && (config->dt_max_s > config->dt_min_s)) ? 1U : 0U;
}

/**
 * @brief 归一化状态向量前四项的四元数
 * @param state 六状态向量，不允许为空
 * @retval QUATERNION_EKF_STATUS_OK表示成功，其他值表示四元数无效
 */
static uint8_t QuaternionEKF_Normalize_State(float state[6])
{
    float norm_squared = 0.0f;
    float inverse_norm = 0.0f;
    uint8_t i = 0U;

    if (state == NULL)
    {
        return QUATERNION_EKF_STATUS_NULL;
    }
    norm_squared = (state[0] * state[0]) + (state[1] * state[1]) + (state[2] * state[2]) + (state[3] * state[3]);
    if ((!isfinite(norm_squared)) || (norm_squared <= QUATERNION_EKF_NORM_EPSILON))
    {
        return QUATERNION_EKF_STATUS_NUMERIC_ERROR;
    }

    inverse_norm = 1.0f / sqrtf(norm_squared);
    for (i = 0U; i < 4U; i++)
    {
        state[i] *= inverse_norm;
    }
    return QUATERNION_EKF_STATUS_OK;
}

/**
 * @brief 根据最新四元数更新标准ZYX欧拉角与连续Yaw
 */
static void QuaternionEKF_Update_Euler_Output(QuaternionEKFInstance* instance)
{
    const float q0 = instance->output.quaternion[0];
    const float q1 = instance->output.quaternion[1];
    const float q2 = instance->output.quaternion[2];
    const float q3 = instance->output.quaternion[3];
    float pitch_sine = 0.0f;

    instance->output.roll_deg = atan2f(
                                    2.0f * ((q0 * q1) + (q2 * q3)),
                                    1.0f - (2.0f * ((q1 * q1) + (q2 * q2))))
                                * QUATERNION_EKF_RAD_TO_DEG;
    pitch_sine = QuaternionEKF_Clamp(2.0f * ((q0 * q2) - (q3 * q1)), -1.0f, 1.0f);
    instance->output.pitch_deg = asinf(pitch_sine) * QUATERNION_EKF_RAD_TO_DEG;
    instance->output.yaw_deg = atan2f(
                                   2.0f * ((q0 * q3) + (q1 * q2)),
                                   1.0f - (2.0f * ((q2 * q2) + (q3 * q3))))
                               * QUATERNION_EKF_RAD_TO_DEG;

    if ((instance->output.yaw_deg - instance->last_yaw_deg) > 180.0f)
    {
        instance->yaw_round_count--;
    } else if ((instance->output.yaw_deg - instance->last_yaw_deg) < -180.0f)
    {
        instance->yaw_round_count++;
    }
    instance->output.yaw_total_deg =
        (360.0f * (float)instance->yaw_round_count) + instance->output.yaw_deg;
    instance->last_yaw_deg = instance->output.yaw_deg;
}

uint8_t QuaternionEKF_Register(
    QuaternionEKFInstance* instance,
    const QuaternionEKF_Init_Config_s* config,
    const float initial_quaternion[4])
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;
    uint8_t i = 0U;

    if ((instance == NULL) || (config == NULL) || (initial_quaternion == NULL))
    {
        return QUATERNION_EKF_STATUS_NULL;
    }
    if (instance->is_initialized != 0U)
    {
        return QUATERNION_EKF_STATUS_ALREADY_INIT;
    }
    if (QuaternionEKF_Is_Config_Valid(config) == 0U)
    {
        return QUATERNION_EKF_STATUS_INVALID_CONFIG;
    }
    for (i = 0U; i < 4U; i++)
    {
        if (!isfinite(initial_quaternion[i]))
        {
            return QUATERNION_EKF_STATUS_INVALID_CONFIG;
        }
    }

    memset(instance, 0, sizeof(*instance));
    instance->config = *config;
    status = Kalman_Filter_Init(
        &instance->filter,
        QUATERNION_EKF_STATE_DIM,
        0U,
        QUATERNION_EKF_MEASUREMENT_DIM);
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        return QUATERNION_EKF_STATUS_FILTER_ERROR;
    }

    instance->filter.owner_id = instance;
    instance->filter.user_func1 = QuaternionEKF_Update_Linearization;
    instance->filter.user_func2 = QuaternionEKF_Set_Observation_Jacobian;
    instance->filter.user_func3 = QuaternionEKF_Apply_Custom_Correction;
    instance->filter.skip_equation_3 = 1U;
    instance->filter.skip_equation_4 = 1U;
    memcpy(instance->filter.f_data, quaternion_ekf_identity_f, sizeof(quaternion_ekf_identity_f));
    memcpy(instance->filter.p_data, quaternion_ekf_initial_p, sizeof(quaternion_ekf_initial_p));
    memcpy(instance->filter.xhat_data, initial_quaternion, sizeof(float) * 4U);
    if (QuaternionEKF_Normalize_State(instance->filter.xhat_data) != QUATERNION_EKF_STATUS_OK)
    {
        return QUATERNION_EKF_STATUS_INVALID_CONFIG;
    }
    memcpy(instance->filter.filtered_value, instance->filter.xhat_data,
           sizeof(float) * QUATERNION_EKF_STATE_DIM);
    memcpy(instance->output.quaternion, instance->filter.xhat_data, sizeof(float) * 4U);
    instance->output.quaternion_norm = 1.0f;
    instance->adaptive_gain_scale = 1.0f;
    instance->is_initialized = 1U;
    QuaternionEKF_Update_Euler_Output(instance);
    return QUATERNION_EKF_STATUS_OK;
}

uint8_t QuaternionEKF_Update(
    QuaternionEKFInstance* instance,
    const float body_gyro_dps[3],
    const float body_accel_g[3],
    float dt_s)
{
    float gyro_rad_s[3] = {0.0f};
    float accel_norm_squared = 0.0f;
    float accel_inverse_norm = 0.0f;
    float lpf_old_weight = 0.0f;
    float lpf_new_weight = 1.0f;
    float half_gyro_dt[3] = {0.0f};
    float quaternion_norm_squared = 0.0f;
    uint8_t filter_status = KALMAN_FILTER_STATUS_OK;
    uint8_t i = 0U;

    if ((instance == NULL) || (body_gyro_dps == NULL) || (body_accel_g == NULL))
    {
        return QUATERNION_EKF_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return QUATERNION_EKF_STATUS_NOT_INIT;
    }
    if ((!isfinite(dt_s)) || (dt_s < instance->config.dt_min_s) || (dt_s > instance->config.dt_max_s))
    {
        return QUATERNION_EKF_STATUS_INVALID_DT;
    }
    for (i = 0U; i < 3U; i++)
    {
        if ((!isfinite(body_gyro_dps[i])) || (!isfinite(body_accel_g[i])))
        {
            return QUATERNION_EKF_STATUS_NUMERIC_ERROR;
        }
    }

    instance->dt_s = dt_s;
    for (i = 0U; i < 3U; i++)
    {
        gyro_rad_s[i] = body_gyro_dps[i] * QUATERNION_EKF_DEG_TO_RAD;
        if (i < 2U)
        {
            gyro_rad_s[i] -= instance->filter.xhat_data[4U + i];
        }
    }

    if (instance->output.update_count == 0U)
    {
        for (i = 0U; i < 3U; i++)
        {
            instance->accel_lpf_g[i] =
                body_accel_g[i] * (float)instance->config.level_accel_z_sign;
        }
    } else if (instance->config.accel_lpf_time_constant_s <= 0.0f)
    {
        for (i = 0U; i < 3U; i++)
        {
            instance->accel_lpf_g[i] =
                body_accel_g[i] * (float)instance->config.level_accel_z_sign;
        }
    } else
    {
        lpf_old_weight = instance->config.accel_lpf_time_constant_s / (dt_s + instance->config.accel_lpf_time_constant_s);
        lpf_new_weight = dt_s / (dt_s + instance->config.accel_lpf_time_constant_s);
        for (i = 0U; i < 3U; i++)
        {
            instance->accel_lpf_g[i] =
                (instance->accel_lpf_g[i] * lpf_old_weight) + (body_accel_g[i] * (float)instance->config.level_accel_z_sign * lpf_new_weight);
        }
    }

    accel_norm_squared =
        (instance->accel_lpf_g[0] * instance->accel_lpf_g[0]) + (instance->accel_lpf_g[1] * instance->accel_lpf_g[1]) + (instance->accel_lpf_g[2] * instance->accel_lpf_g[2]);
    if ((!isfinite(accel_norm_squared)) || (accel_norm_squared <= QUATERNION_EKF_NORM_EPSILON))
    {
        return QUATERNION_EKF_STATUS_INVALID_ACCEL;
    }
    instance->output.accel_norm_g = sqrtf(accel_norm_squared);
    accel_inverse_norm = 1.0f / instance->output.accel_norm_g;
    for (i = 0U; i < 3U; i++)
    {
        instance->filter.measured_vector[i] = instance->accel_lpf_g[i] * accel_inverse_norm;
    }

    instance->output.gyro_norm_rad_s = sqrtf(
        (gyro_rad_s[0] * gyro_rad_s[0]) + (gyro_rad_s[1] * gyro_rad_s[1]) + (gyro_rad_s[2] * gyro_rad_s[2]));
    instance->output.stable_flag =
        ((instance->output.gyro_norm_rad_s < instance->config.stable_gyro_max_rad_s) && (instance->output.accel_norm_g >= instance->config.stable_accel_min_g) && (instance->output.accel_norm_g <= instance->config.stable_accel_max_g)) ? 1U : 0U;

    memcpy(instance->filter.f_data, quaternion_ekf_identity_f, sizeof(quaternion_ekf_identity_f));
    for (i = 0U; i < 3U; i++)
    {
        half_gyro_dt[i] = 0.5f * gyro_rad_s[i] * dt_s;
    }
    instance->filter.f_data[1] = -half_gyro_dt[0];
    instance->filter.f_data[2] = -half_gyro_dt[1];
    instance->filter.f_data[3] = -half_gyro_dt[2];
    instance->filter.f_data[6] = half_gyro_dt[0];
    instance->filter.f_data[8] = half_gyro_dt[2];
    instance->filter.f_data[9] = -half_gyro_dt[1];
    instance->filter.f_data[12] = half_gyro_dt[1];
    instance->filter.f_data[13] = -half_gyro_dt[2];
    instance->filter.f_data[15] = half_gyro_dt[0];
    instance->filter.f_data[18] = half_gyro_dt[2];
    instance->filter.f_data[19] = half_gyro_dt[1];
    instance->filter.f_data[20] = -half_gyro_dt[0];

    memset(instance->filter.q_data, 0, sizeof(instance->filter.q_data));
    memset(instance->filter.r_data, 0, sizeof(instance->filter.r_data));
    instance->filter.q_data[0] = instance->config.process_noise_quaternion * dt_s;
    instance->filter.q_data[7] = instance->config.process_noise_quaternion * dt_s;
    instance->filter.q_data[14] = instance->config.process_noise_quaternion * dt_s;
    instance->filter.q_data[21] = instance->config.process_noise_quaternion * dt_s;
    instance->filter.q_data[28] = instance->config.process_noise_gyro_bias * dt_s;
    instance->filter.q_data[35] = instance->config.process_noise_gyro_bias * dt_s;
    instance->filter.r_data[0] = instance->config.measurement_noise_accel;
    instance->filter.r_data[4] = instance->config.measurement_noise_accel;
    instance->filter.r_data[8] = instance->config.measurement_noise_accel;

    filter_status = Kalman_Filter_Update(&instance->filter);
    instance->output.matrix_status = instance->filter.matrix_status;
    if (filter_status != KALMAN_FILTER_STATUS_OK)
    {
        return QUATERNION_EKF_STATUS_FILTER_ERROR;
    }
    if (QuaternionEKF_Normalize_State(instance->filter.xhat_data) != QUATERNION_EKF_STATUS_OK)
    {
        return QUATERNION_EKF_STATUS_NUMERIC_ERROR;
    }
    memcpy(instance->filter.filtered_value, instance->filter.xhat_data,
           sizeof(float) * QUATERNION_EKF_STATE_DIM);
    memcpy(instance->output.quaternion, instance->filter.xhat_data, sizeof(float) * 4U);
    instance->output.gyro_bias_rad_s[0] = instance->filter.xhat_data[4];
    instance->output.gyro_bias_rad_s[1] = instance->filter.xhat_data[5];
    instance->output.gyro_bias_rad_s[2] = 0.0f;
    quaternion_norm_squared =
        (instance->output.quaternion[0] * instance->output.quaternion[0]) + (instance->output.quaternion[1] * instance->output.quaternion[1]) + (instance->output.quaternion[2] * instance->output.quaternion[2]) + (instance->output.quaternion[3] * instance->output.quaternion[3]);
    instance->output.quaternion_norm = sqrtf(quaternion_norm_squared);
    instance->output.update_count++;
    QuaternionEKF_Update_Euler_Output(instance);
    return QUATERNION_EKF_STATUS_OK;
}

uint8_t QuaternionEKF_Get_Output(
    const QuaternionEKFInstance* instance,
    QuaternionEKF_Output_s* output)
{
    if ((instance == NULL) || (output == NULL))
    {
        return QUATERNION_EKF_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return QUATERNION_EKF_STATUS_NOT_INIT;
    }
    *output = instance->output;
    return QUATERNION_EKF_STATUS_OK;
}

/**
 * @brief 归一化先验四元数并更新零偏对状态转移的线性化项
 */
static uint8_t QuaternionEKF_Update_Linearization(KalmanFilterInstance* filter)
{
    QuaternionEKFInstance* instance = NULL;
    float q0 = 0.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;

    if ((filter == NULL) || (filter->owner_id == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    instance = (QuaternionEKFInstance*)filter->owner_id;
    if (QuaternionEKF_Normalize_State(filter->xhatminus_data) != QUATERNION_EKF_STATUS_OK)
    {
        return KALMAN_FILTER_STATUS_CALLBACK_ERROR;
    }

    q0 = filter->xhatminus_data[0];
    q1 = filter->xhatminus_data[1];
    q2 = filter->xhatminus_data[2];
    q3 = filter->xhatminus_data[3];
    filter->f_data[4] = q1 * instance->dt_s * 0.5f;
    filter->f_data[5] = q2 * instance->dt_s * 0.5f;
    filter->f_data[10] = -q0 * instance->dt_s * 0.5f;
    filter->f_data[11] = q3 * instance->dt_s * 0.5f;
    filter->f_data[16] = -q3 * instance->dt_s * 0.5f;
    filter->f_data[17] = -q0 * instance->dt_s * 0.5f;
    filter->f_data[22] = q2 * instance->dt_s * 0.5f;
    filter->f_data[23] = -q1 * instance->dt_s * 0.5f;

    filter->p_data[28] /= instance->config.fading_factor;
    filter->p_data[35] /= instance->config.fading_factor;
    if (filter->p_data[28] > 10000.0f)
    {
        filter->p_data[28] = 10000.0f;
    }
    if (filter->p_data[35] > 10000.0f)
    {
        filter->p_data[35] = 10000.0f;
    }
    return KALMAN_FILTER_STATUS_OK;
}

/**
 * @brief 根据先验四元数构造归一化重力观测的雅可比矩阵
 */
static uint8_t QuaternionEKF_Set_Observation_Jacobian(KalmanFilterInstance* filter)
{
    float q0_twice = 0.0f;
    float q1_twice = 0.0f;
    float q2_twice = 0.0f;
    float q3_twice = 0.0f;

    if (filter == NULL)
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    q0_twice = 2.0f * filter->xhatminus_data[0];
    q1_twice = 2.0f * filter->xhatminus_data[1];
    q2_twice = 2.0f * filter->xhatminus_data[2];
    q3_twice = 2.0f * filter->xhatminus_data[3];
    memset(filter->h_data, 0, sizeof(filter->h_data));

    filter->h_data[0] = -q2_twice;
    filter->h_data[1] = q3_twice;
    filter->h_data[2] = -q0_twice;
    filter->h_data[3] = q1_twice;
    filter->h_data[6] = q1_twice;
    filter->h_data[7] = q0_twice;
    filter->h_data[8] = q3_twice;
    filter->h_data[9] = q2_twice;
    filter->h_data[12] = q0_twice;
    filter->h_data[13] = -q1_twice;
    filter->h_data[14] = -q2_twice;
    filter->h_data[15] = q3_twice;
    return KALMAN_FILTER_STATUS_OK;
}

/**
 * @brief 执行原算法的卡方检验、自适应增益和状态修正
 */
static uint8_t QuaternionEKF_Apply_Custom_Correction(KalmanFilterInstance* filter)
{
    QuaternionEKFInstance* instance = NULL;
    Kalman_Matrix_s chi_square_matrix = {0};
    float q0 = 0.0f;
    float q1 = 0.0f;
    float q2 = 0.0f;
    float q3 = 0.0f;
    uint8_t status = KALMAN_FILTER_STATUS_OK;
    uint8_t i = 0U;
    uint8_t j = 0U;

    if ((filter == NULL) || (filter->owner_id == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    instance = (QuaternionEKFInstance*)filter->owner_id;

    status = Kalman_Matrix_Transpose(&filter->h, &filter->ht);
    filter->temp_matrix.num_rows = QUATERNION_EKF_MEASUREMENT_DIM;
    filter->temp_matrix.num_cols = QUATERNION_EKF_STATE_DIM;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&filter->h, &filter->pminus, &filter->temp_matrix);
    }
    filter->temp_matrix1.num_rows = QUATERNION_EKF_MEASUREMENT_DIM;
    filter->temp_matrix1.num_cols = QUATERNION_EKF_MEASUREMENT_DIM;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&filter->temp_matrix, &filter->ht, &filter->temp_matrix1);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Add(&filter->temp_matrix1, &filter->r, &filter->s);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Inverse(&filter->s, &filter->temp_matrix1);
    }
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        return status;
    }

    q0 = filter->xhatminus_data[0];
    q1 = filter->xhatminus_data[1];
    q2 = filter->xhatminus_data[2];
    q3 = filter->xhatminus_data[3];
    filter->temp_vector.num_rows = QUATERNION_EKF_MEASUREMENT_DIM;
    filter->temp_vector.num_cols = 1U;
    filter->temp_vector_data[0] = 2.0f * ((q1 * q3) - (q0 * q2));
    filter->temp_vector_data[1] = 2.0f * ((q0 * q1) + (q2 * q3));
    filter->temp_vector_data[2] =
        (q0 * q0) - (q1 * q1) - (q2 * q2) + (q3 * q3);
    for (i = 0U; i < 3U; i++)
    {
        instance->orientation_cosine[i] = acosf(QuaternionEKF_Clamp(
            fabsf(filter->temp_vector_data[i]), 0.0f, 1.0f));
    }

    filter->temp_vector1.num_rows = QUATERNION_EKF_MEASUREMENT_DIM;
    filter->temp_vector1.num_cols = 1U;
    status = Kalman_Matrix_Subtract(&filter->z, &filter->temp_vector, &filter->temp_vector1);
    filter->temp_matrix.num_rows = QUATERNION_EKF_MEASUREMENT_DIM;
    filter->temp_matrix.num_cols = 1U;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&filter->temp_matrix1, &filter->temp_vector1, &filter->temp_matrix);
    }
    filter->temp_vector.num_rows = 1U;
    filter->temp_vector.num_cols = QUATERNION_EKF_MEASUREMENT_DIM;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Transpose(&filter->temp_vector1, &filter->temp_vector);
    }
    (void)Kalman_Matrix_Init(&chi_square_matrix, 1U, 1U, &instance->output.chi_square);
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&filter->temp_vector, &filter->temp_matrix, &chi_square_matrix);
    }
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        return status;
    }

    if (instance->output.chi_square < (0.5f * QUATERNION_EKF_CHI_THRESHOLD))
    {
        instance->output.converged_flag = 1U;
    }
    if ((instance->output.chi_square > QUATERNION_EKF_CHI_THRESHOLD) && (instance->output.converged_flag != 0U))
    {
        if (instance->output.stable_flag != 0U)
        {
            instance->output.error_count++;
        } else
        {
            instance->output.error_count = 0U;
        }

        if (instance->output.error_count > 50U)
        {
            instance->output.converged_flag = 0U;
            filter->skip_equation_5 = 0U;
        } else
        {
            memcpy(filter->xhat_data, filter->xhatminus_data,
                   sizeof(float) * QUATERNION_EKF_STATE_DIM);
            memcpy(filter->p_data, filter->pminus_data,
                   sizeof(float) * QUATERNION_EKF_STATE_DIM * QUATERNION_EKF_STATE_DIM);
            filter->skip_equation_5 = 1U;
            return KALMAN_FILTER_STATUS_OK;
        }
    } else
    {
        if ((instance->output.chi_square > (0.1f * QUATERNION_EKF_CHI_THRESHOLD)) && (instance->output.converged_flag != 0U))
        {
            instance->adaptive_gain_scale =
                (QUATERNION_EKF_CHI_THRESHOLD - instance->output.chi_square) / (0.9f * QUATERNION_EKF_CHI_THRESHOLD);
        } else
        {
            instance->adaptive_gain_scale = 1.0f;
        }
        instance->output.error_count = 0U;
        filter->skip_equation_5 = 0U;
    }

    filter->temp_matrix.num_rows = QUATERNION_EKF_STATE_DIM;
    filter->temp_matrix.num_cols = QUATERNION_EKF_MEASUREMENT_DIM;
    status = Kalman_Matrix_Multiply(&filter->pminus, &filter->ht, &filter->temp_matrix);
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&filter->temp_matrix, &filter->temp_matrix1, &filter->k);
    }
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        return status;
    }

    for (i = 0U; i < (QUATERNION_EKF_STATE_DIM * QUATERNION_EKF_MEASUREMENT_DIM); i++)
    {
        filter->k_data[i] *= instance->adaptive_gain_scale;
    }
    for (i = 4U; i < 6U; i++)
    {
        for (j = 0U; j < 3U; j++)
        {
            filter->k_data[(uint16_t)i * 3U + j] *=
                instance->orientation_cosine[i - 4U] / QUATERNION_EKF_HALF_PI_RAD;
        }
    }

    filter->temp_vector.num_rows = QUATERNION_EKF_STATE_DIM;
    filter->temp_vector.num_cols = 1U;
    status = Kalman_Matrix_Multiply(&filter->k, &filter->temp_vector1, &filter->temp_vector);
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        return status;
    }
    if (instance->output.converged_flag != 0U)
    {
        const float correction_limit = 1.0e-2f * instance->dt_s;
        for (i = 4U; i < 6U; i++)
        {
            filter->temp_vector_data[i] = QuaternionEKF_Clamp(
                filter->temp_vector_data[i], -correction_limit, correction_limit);
        }
    }

    /* 六轴观测不能约束绝对航向，沿用原算法策略，不直接修正四元数z分量。 */
    filter->temp_vector_data[3] = 0.0f;
    return Kalman_Matrix_Add(&filter->xhatminus, &filter->temp_vector, &filter->xhat);
}
