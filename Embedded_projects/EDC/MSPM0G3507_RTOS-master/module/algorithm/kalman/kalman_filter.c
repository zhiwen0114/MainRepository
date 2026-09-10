/**
 ******************************************************************************
 * @file    kalman_filter.c
 * @author  Xun Wei
 * @brief   固定容量卡尔曼滤波器实现
 * @note    由原STM32F4/CMSIS-DSP版本适配，保留黄金五式与用户扩展步骤。
 ******************************************************************************
 */

#include "kalman_filter.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define KALMAN_MATRIX_PIVOT_EPSILON 1.0e-12f /**< 求逆时判定奇异的主元下限 */

static uint8_t Kalman_Filter_Run_Callback(
    KalmanFilterInstance* instance,
    Kalman_Filter_Callback_Func callback);
static uint8_t Kalman_Filter_Update_State_Prior(KalmanFilterInstance* instance);
static uint8_t Kalman_Filter_Update_Covariance_Prior(KalmanFilterInstance* instance);
static uint8_t Kalman_Filter_Update_Gain(KalmanFilterInstance* instance);
static uint8_t Kalman_Filter_Update_State_Posterior(KalmanFilterInstance* instance);
static uint8_t Kalman_Filter_Update_Covariance_Posterior(KalmanFilterInstance* instance);

uint8_t Kalman_Matrix_Init(Kalman_Matrix_s* matrix, uint8_t rows, uint8_t cols, float* data)
{
    if ((matrix == NULL) || (data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((rows == 0U) || (cols == 0U) || (((uint16_t)rows * (uint16_t)cols) > KALMAN_FILTER_MAX_MATRIX_ELEMENTS))
    {
        return KALMAN_FILTER_STATUS_INVALID_DIMENSION;
    }

    matrix->num_rows = rows;
    matrix->num_cols = cols;
    matrix->data = data;
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Matrix_Add(
    const Kalman_Matrix_s* left,
    const Kalman_Matrix_s* right,
    Kalman_Matrix_s* result)
{
    uint16_t i = 0U;
    uint16_t element_count = 0U;

    if ((left == NULL) || (right == NULL) || (result == NULL) || (left->data == NULL) || (right->data == NULL) || (result->data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((left->num_rows != right->num_rows) || (left->num_cols != right->num_cols) || (result->num_rows != left->num_rows) || (result->num_cols != left->num_cols))
    {
        return KALMAN_FILTER_STATUS_SIZE_MISMATCH;
    }

    element_count = (uint16_t)left->num_rows * (uint16_t)left->num_cols;
    for (i = 0U; i < element_count; i++)
    {
        result->data[i] = left->data[i] + right->data[i];
    }
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Matrix_Subtract(
    const Kalman_Matrix_s* left,
    const Kalman_Matrix_s* right,
    Kalman_Matrix_s* result)
{
    uint16_t i = 0U;
    uint16_t element_count = 0U;

    if ((left == NULL) || (right == NULL) || (result == NULL) || (left->data == NULL) || (right->data == NULL) || (result->data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((left->num_rows != right->num_rows) || (left->num_cols != right->num_cols) || (result->num_rows != left->num_rows) || (result->num_cols != left->num_cols))
    {
        return KALMAN_FILTER_STATUS_SIZE_MISMATCH;
    }

    element_count = (uint16_t)left->num_rows * (uint16_t)left->num_cols;
    for (i = 0U; i < element_count; i++)
    {
        result->data[i] = left->data[i] - right->data[i];
    }
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Matrix_Multiply(
    const Kalman_Matrix_s* left,
    const Kalman_Matrix_s* right,
    Kalman_Matrix_s* result)
{
    uint8_t row = 0U;
    uint8_t col = 0U;
    uint8_t inner = 0U;

    if ((left == NULL) || (right == NULL) || (result == NULL) || (left->data == NULL) || (right->data == NULL) || (result->data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((left->num_cols != right->num_rows) || (result->num_rows != left->num_rows) || (result->num_cols != right->num_cols))
    {
        return KALMAN_FILTER_STATUS_SIZE_MISMATCH;
    }

    for (row = 0U; row < result->num_rows; row++)
    {
        for (col = 0U; col < result->num_cols; col++)
        {
            float sum = 0.0f;
            for (inner = 0U; inner < left->num_cols; inner++)
            {
                sum += left->data[(uint16_t)row * left->num_cols + inner] * right->data[(uint16_t)inner * right->num_cols + col];
            }
            result->data[(uint16_t)row * result->num_cols + col] = sum;
        }
    }
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Matrix_Transpose(const Kalman_Matrix_s* input, Kalman_Matrix_s* result)
{
    uint8_t row = 0U;
    uint8_t col = 0U;

    if ((input == NULL) || (result == NULL) || (input->data == NULL) || (result->data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((result->num_rows != input->num_cols) || (result->num_cols != input->num_rows))
    {
        return KALMAN_FILTER_STATUS_SIZE_MISMATCH;
    }

    for (row = 0U; row < input->num_rows; row++)
    {
        for (col = 0U; col < input->num_cols; col++)
        {
            result->data[(uint16_t)col * result->num_cols + row] =
                input->data[(uint16_t)row * input->num_cols + col];
        }
    }
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Matrix_Inverse(const Kalman_Matrix_s* input, Kalman_Matrix_s* result)
{
    float augmented[KALMAN_FILTER_MAX_MEASUREMENT_DIM]
                   [KALMAN_FILTER_MAX_MEASUREMENT_DIM * 2U] = {{0.0f}};
    uint8_t dimension = 0U;
    uint8_t row = 0U;
    uint8_t col = 0U;
    uint8_t pivot = 0U;

    if ((input == NULL) || (result == NULL) || (input->data == NULL) || (result->data == NULL))
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((input->num_rows != input->num_cols) || (result->num_rows != input->num_rows) || (result->num_cols != input->num_cols) || (input->num_rows > KALMAN_FILTER_MAX_MEASUREMENT_DIM))
    {
        return KALMAN_FILTER_STATUS_SIZE_MISMATCH;
    }

    dimension = input->num_rows;
    for (row = 0U; row < dimension; row++)
    {
        for (col = 0U; col < dimension; col++)
        {
            augmented[row][col] = input->data[(uint16_t)row * dimension + col];
            augmented[row][dimension + col] = (row == col) ? 1.0f : 0.0f;
        }
    }

    for (pivot = 0U; pivot < dimension; pivot++)
    {
        uint8_t best_row = pivot;
        float best_value = fabsf(augmented[pivot][pivot]);
        float pivot_value = 0.0f;

        for (row = (uint8_t)(pivot + 1U); row < dimension; row++)
        {
            float candidate = fabsf(augmented[row][pivot]);
            if (candidate > best_value)
            {
                best_value = candidate;
                best_row = row;
            }
        }
        if (best_value <= KALMAN_MATRIX_PIVOT_EPSILON)
        {
            return KALMAN_FILTER_STATUS_SINGULAR;
        }
        if (best_row != pivot)
        {
            for (col = 0U; col < (uint8_t)(dimension * 2U); col++)
            {
                float swap = augmented[pivot][col];
                augmented[pivot][col] = augmented[best_row][col];
                augmented[best_row][col] = swap;
            }
        }

        pivot_value = augmented[pivot][pivot];
        for (col = 0U; col < (uint8_t)(dimension * 2U); col++)
        {
            augmented[pivot][col] /= pivot_value;
        }
        for (row = 0U; row < dimension; row++)
        {
            float scale = 0.0f;
            if (row == pivot)
            {
                continue;
            }
            scale = augmented[row][pivot];
            for (col = 0U; col < (uint8_t)(dimension * 2U); col++)
            {
                augmented[row][col] -= scale * augmented[pivot][col];
            }
        }
    }

    for (row = 0U; row < dimension; row++)
    {
        for (col = 0U; col < dimension; col++)
        {
            result->data[(uint16_t)row * dimension + col] = augmented[row][dimension + col];
        }
    }
    return KALMAN_FILTER_STATUS_OK;
}

uint8_t Kalman_Filter_Init(
    KalmanFilterInstance* instance,
    uint8_t state_dim,
    uint8_t control_dim,
    uint8_t measurement_dim)
{
    if (instance == NULL)
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if ((state_dim == 0U) || (state_dim > KALMAN_FILTER_MAX_STATE_DIM) || (control_dim > KALMAN_FILTER_MAX_CONTROL_DIM) || (measurement_dim == 0U) || (measurement_dim > KALMAN_FILTER_MAX_MEASUREMENT_DIM))
    {
        return KALMAN_FILTER_STATUS_INVALID_DIMENSION;
    }

    memset(instance, 0, sizeof(*instance));
    instance->state_dim = state_dim;
    instance->control_dim = control_dim;
    instance->measurement_dim = measurement_dim;

    (void)Kalman_Matrix_Init(&instance->xhat, state_dim, 1U, instance->xhat_data);
    (void)Kalman_Matrix_Init(&instance->xhatminus, state_dim, 1U, instance->xhatminus_data);
    if (control_dim > 0U)
    {
        (void)Kalman_Matrix_Init(&instance->u, control_dim, 1U, instance->u_data);
        (void)Kalman_Matrix_Init(&instance->b, state_dim, control_dim, instance->b_data);
    }
    (void)Kalman_Matrix_Init(&instance->z, measurement_dim, 1U, instance->z_data);
    (void)Kalman_Matrix_Init(&instance->p, state_dim, state_dim, instance->p_data);
    (void)Kalman_Matrix_Init(&instance->pminus, state_dim, state_dim, instance->pminus_data);
    (void)Kalman_Matrix_Init(&instance->f, state_dim, state_dim, instance->f_data);
    (void)Kalman_Matrix_Init(&instance->ft, state_dim, state_dim, instance->ft_data);
    (void)Kalman_Matrix_Init(&instance->h, measurement_dim, state_dim, instance->h_data);
    (void)Kalman_Matrix_Init(&instance->ht, state_dim, measurement_dim, instance->ht_data);
    (void)Kalman_Matrix_Init(&instance->q, state_dim, state_dim, instance->q_data);
    (void)Kalman_Matrix_Init(&instance->r, measurement_dim, measurement_dim, instance->r_data);
    (void)Kalman_Matrix_Init(&instance->k, state_dim, measurement_dim, instance->k_data);
    (void)Kalman_Matrix_Init(&instance->s, measurement_dim, measurement_dim, instance->s_data);
    (void)Kalman_Matrix_Init(&instance->temp_matrix, state_dim, state_dim, instance->temp_matrix_data);
    (void)Kalman_Matrix_Init(&instance->temp_matrix1, state_dim, state_dim, instance->temp_matrix1_data);
    (void)Kalman_Matrix_Init(&instance->temp_vector, state_dim, 1U, instance->temp_vector_data);
    (void)Kalman_Matrix_Init(&instance->temp_vector1, state_dim, 1U, instance->temp_vector1_data);

    instance->is_initialized = 1U;
    return KALMAN_FILTER_STATUS_OK;
}

static uint8_t Kalman_Filter_Run_Callback(
    KalmanFilterInstance* instance,
    Kalman_Filter_Callback_Func callback)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (callback != NULL)
    {
        status = callback(instance);
        if (status != KALMAN_FILTER_STATUS_OK)
        {
            instance->matrix_status = (int8_t)status;
            return KALMAN_FILTER_STATUS_CALLBACK_ERROR;
        }
    }
    return KALMAN_FILTER_STATUS_OK;
}

static uint8_t Kalman_Filter_Update_State_Prior(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (instance->skip_equation_1 != 0U)
    {
        return KALMAN_FILTER_STATUS_OK;
    }
    status = Kalman_Matrix_Multiply(&instance->f, &instance->xhat, &instance->xhatminus);
    if ((status == KALMAN_FILTER_STATUS_OK) && (instance->control_dim > 0U))
    {
        instance->temp_vector.num_rows = instance->state_dim;
        instance->temp_vector.num_cols = 1U;
        status = Kalman_Matrix_Multiply(&instance->b, &instance->u, &instance->temp_vector);
        if (status == KALMAN_FILTER_STATUS_OK)
        {
            status = Kalman_Matrix_Add(&instance->xhatminus, &instance->temp_vector, &instance->xhatminus);
        }
    }
    return status;
}

static uint8_t Kalman_Filter_Update_Covariance_Prior(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (instance->skip_equation_2 != 0U)
    {
        return KALMAN_FILTER_STATUS_OK;
    }
    status = Kalman_Matrix_Transpose(&instance->f, &instance->ft);
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        instance->temp_matrix.num_rows = instance->state_dim;
        instance->temp_matrix.num_cols = instance->state_dim;
        status = Kalman_Matrix_Multiply(&instance->f, &instance->p, &instance->temp_matrix);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->temp_matrix, &instance->ft, &instance->pminus);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Add(&instance->pminus, &instance->q, &instance->pminus);
    }
    return status;
}

static uint8_t Kalman_Filter_Update_Gain(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (instance->skip_equation_3 != 0U)
    {
        return KALMAN_FILTER_STATUS_OK;
    }
    status = Kalman_Matrix_Transpose(&instance->h, &instance->ht);
    instance->temp_matrix.num_rows = instance->measurement_dim;
    instance->temp_matrix.num_cols = instance->state_dim;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->h, &instance->pminus, &instance->temp_matrix);
    }
    instance->temp_matrix1.num_rows = instance->measurement_dim;
    instance->temp_matrix1.num_cols = instance->measurement_dim;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->temp_matrix, &instance->ht, &instance->temp_matrix1);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Add(&instance->temp_matrix1, &instance->r, &instance->s);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Inverse(&instance->s, &instance->temp_matrix1);
    }
    instance->temp_matrix.num_rows = instance->state_dim;
    instance->temp_matrix.num_cols = instance->measurement_dim;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->pminus, &instance->ht, &instance->temp_matrix);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->temp_matrix, &instance->temp_matrix1, &instance->k);
    }
    return status;
}

static uint8_t Kalman_Filter_Update_State_Posterior(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (instance->skip_equation_4 != 0U)
    {
        return KALMAN_FILTER_STATUS_OK;
    }
    instance->temp_vector.num_rows = instance->measurement_dim;
    instance->temp_vector.num_cols = 1U;
    status = Kalman_Matrix_Multiply(&instance->h, &instance->xhatminus, &instance->temp_vector);
    instance->temp_vector1.num_rows = instance->measurement_dim;
    instance->temp_vector1.num_cols = 1U;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Subtract(&instance->z, &instance->temp_vector, &instance->temp_vector1);
    }
    instance->temp_vector.num_rows = instance->state_dim;
    instance->temp_vector.num_cols = 1U;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->k, &instance->temp_vector1, &instance->temp_vector);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Add(&instance->xhatminus, &instance->temp_vector, &instance->xhat);
    }
    return status;
}

static uint8_t Kalman_Filter_Update_Covariance_Posterior(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;

    if (instance->skip_equation_5 != 0U)
    {
        return KALMAN_FILTER_STATUS_OK;
    }
    instance->temp_matrix.num_rows = instance->state_dim;
    instance->temp_matrix.num_cols = instance->state_dim;
    status = Kalman_Matrix_Multiply(&instance->k, &instance->h, &instance->temp_matrix);
    instance->temp_matrix1.num_rows = instance->state_dim;
    instance->temp_matrix1.num_cols = instance->state_dim;
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Multiply(&instance->temp_matrix, &instance->pminus, &instance->temp_matrix1);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Matrix_Subtract(&instance->pminus, &instance->temp_matrix1, &instance->p);
    }
    return status;
}

uint8_t Kalman_Filter_Update(KalmanFilterInstance* instance)
{
    uint8_t status = KALMAN_FILTER_STATUS_OK;
    uint8_t i = 0U;

    if (instance == NULL)
    {
        return KALMAN_FILTER_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return KALMAN_FILTER_STATUS_NOT_INIT;
    }

    instance->matrix_status = (int8_t)KALMAN_FILTER_STATUS_OK;
    memcpy(instance->z_data, instance->measured_vector,
           sizeof(float) * instance->measurement_dim);
    memset(instance->measured_vector, 0, sizeof(instance->measured_vector));
    if (instance->control_dim > 0U)
    {
        memcpy(instance->u_data, instance->control_vector,
               sizeof(float) * instance->control_dim);
        memset(instance->control_vector, 0, sizeof(instance->control_vector));
    }

    status = Kalman_Filter_Run_Callback(instance, instance->user_func0);
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Update_State_Prior(instance);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Run_Callback(instance, instance->user_func1);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Update_Covariance_Prior(instance);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Run_Callback(instance, instance->user_func2);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Update_Gain(instance);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Run_Callback(instance, instance->user_func3);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Update_State_Posterior(instance);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Run_Callback(instance, instance->user_func4);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Update_Covariance_Posterior(instance);
    }
    if (status == KALMAN_FILTER_STATUS_OK)
    {
        status = Kalman_Filter_Run_Callback(instance, instance->user_func5);
    }
    if (status != KALMAN_FILTER_STATUS_OK)
    {
        if (instance->matrix_status == (int8_t)KALMAN_FILTER_STATUS_OK)
        {
            instance->matrix_status = (int8_t)status;
        }
        return status;
    }

    for (i = 0U; i < instance->state_dim; i++)
    {
        uint16_t diagonal_index = (uint16_t)i * instance->state_dim + i;
        if (instance->p_data[diagonal_index] < instance->state_min_variance[i])
        {
            instance->p_data[diagonal_index] = instance->state_min_variance[i];
        }
    }
    memcpy(instance->filtered_value, instance->xhat_data,
           sizeof(float) * instance->state_dim);
    return Kalman_Filter_Run_Callback(instance, instance->user_func6);
}
