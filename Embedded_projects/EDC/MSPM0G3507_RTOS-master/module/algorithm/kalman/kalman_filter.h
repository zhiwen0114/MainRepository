/**
 ******************************************************************************
 * @file    kalman_filter.h
 * @author  Xun Wei
 * @brief   固定容量卡尔曼滤波器结构体与接口声明
 * @note    本文件属于module层，由原STM32F4动态内存版本适配而来。
 *          实现不依赖MCU SDK或CMSIS-DSP，全部运行内存由实例静态持有。
 ******************************************************************************
 */

#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdint.h>

#define KALMAN_FILTER_MAX_STATE_DIM 6U        /**< 最大状态维数 */
#define KALMAN_FILTER_MAX_CONTROL_DIM 3U      /**< 最大控制量维数 */
#define KALMAN_FILTER_MAX_MEASUREMENT_DIM 3U  /**< 最大观测量维数 */
#define KALMAN_FILTER_MAX_MATRIX_ELEMENTS 36U /**< 单个工作矩阵最大元素数 */

/**
 * @brief 卡尔曼滤波器状态码
 */
typedef enum
{
    KALMAN_FILTER_STATUS_OK = 0U,                /**< 操作成功 */
    KALMAN_FILTER_STATUS_NULL = 1U,              /**< 输入指针为空 */
    KALMAN_FILTER_STATUS_INVALID_DIMENSION = 2U, /**< 维数为0或超过固定容量 */
    KALMAN_FILTER_STATUS_SIZE_MISMATCH = 3U,     /**< 矩阵维数不满足运算要求 */
    KALMAN_FILTER_STATUS_SINGULAR = 4U,          /**< 待求逆矩阵奇异 */
    KALMAN_FILTER_STATUS_NOT_INIT = 5U,          /**< 实例尚未初始化 */
    KALMAN_FILTER_STATUS_CALLBACK_ERROR = 6U     /**< 用户扩展步骤执行失败 */
} Kalman_Filter_Status_e;

/**
 * @brief 轻量浮点矩阵描述符
 * @note  数据存储由KalmanFilterInstance持有，矩阵描述符不拥有内存。
 */
typedef struct
{
    uint8_t num_rows; /**< 行数 */
    uint8_t num_cols; /**< 列数 */
    float* data;      /**< 行优先数据指针，生命周期与所属滤波实例一致，不允许为空 */
} Kalman_Matrix_s;

struct KalmanFilterInstance;

/**
 * @brief 卡尔曼滤波扩展步骤回调函数
 * @param instance 当前滤波实例，不允许为空
 * @retval KALMAN_FILTER_STATUS_OK表示成功，其他值表示扩展步骤失败
 */
typedef uint8_t (*Kalman_Filter_Callback_Func)(struct KalmanFilterInstance* instance);

/**
 * @brief 固定容量卡尔曼滤波运行实例
 * @note  调用者持有实例存储；初始化后禁止并发调用同一实例。
 */
typedef struct KalmanFilterInstance
{
    uint8_t state_dim;       /**< 当前状态维数，范围1～6 */
    uint8_t control_dim;     /**< 当前控制量维数，范围0～3 */
    uint8_t measurement_dim; /**< 当前观测量维数，范围1～3 */
    uint8_t is_initialized;  /**< 0表示未初始化，非0表示可更新 */
    uint8_t skip_equation_1; /**< 非0跳过状态先验更新 */
    uint8_t skip_equation_2; /**< 非0跳过协方差先验更新 */
    uint8_t skip_equation_3; /**< 非0跳过标准卡尔曼增益计算 */
    uint8_t skip_equation_4; /**< 非0跳过标准状态后验更新 */
    uint8_t skip_equation_5; /**< 非0跳过协方差后验更新 */
    int8_t matrix_status;    /**< 最近一次矩阵运算状态，定义见Kalman_Filter_Status_e */
    void* owner_id;          /**< 所属上层算法实例指针，仅借用，不转移所有权，允许为空 */

    Kalman_Filter_Callback_Func user_func0; /**< 取得观测后的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func1; /**< 状态先验更新后的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func2; /**< 协方差先验更新后的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func3; /**< 增益计算位置的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func4; /**< 状态后验更新后的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func5; /**< 协方差后验更新后的扩展步骤，允许为空 */
    Kalman_Filter_Callback_Func user_func6; /**< 输出复制后的扩展步骤，允许为空 */

    float filtered_value[KALMAN_FILTER_MAX_STATE_DIM];        /**< 最新滤波输出 */
    float measured_vector[KALMAN_FILTER_MAX_MEASUREMENT_DIM]; /**< 本周期观测输入 */
    float control_vector[KALMAN_FILTER_MAX_CONTROL_DIM];      /**< 本周期控制输入 */
    float state_min_variance[KALMAN_FILTER_MAX_STATE_DIM];    /**< 各状态最小方差 */

    Kalman_Matrix_s xhat;         /**< 状态后验估计 */
    Kalman_Matrix_s xhatminus;    /**< 状态先验估计 */
    Kalman_Matrix_s u;            /**< 控制向量 */
    Kalman_Matrix_s z;            /**< 观测向量 */
    Kalman_Matrix_s p;            /**< 状态后验协方差 */
    Kalman_Matrix_s pminus;       /**< 状态先验协方差 */
    Kalman_Matrix_s f;            /**< 状态转移矩阵 */
    Kalman_Matrix_s ft;           /**< 状态转移矩阵转置 */
    Kalman_Matrix_s b;            /**< 控制矩阵 */
    Kalman_Matrix_s h;            /**< 观测雅可比矩阵 */
    Kalman_Matrix_s ht;           /**< 观测雅可比矩阵转置 */
    Kalman_Matrix_s q;            /**< 过程噪声协方差 */
    Kalman_Matrix_s r;            /**< 观测噪声协方差 */
    Kalman_Matrix_s k;            /**< 卡尔曼增益 */
    Kalman_Matrix_s s;            /**< 新息协方差 */
    Kalman_Matrix_s temp_matrix;  /**< 通用矩阵工作区 */
    Kalman_Matrix_s temp_matrix1; /**< 通用矩阵工作区 */
    Kalman_Matrix_s temp_vector;  /**< 通用向量工作区 */
    Kalman_Matrix_s temp_vector1; /**< 通用向量工作区 */

    float xhat_data[KALMAN_FILTER_MAX_STATE_DIM];                                        /**< xhat矩阵静态存储区 */
    float xhatminus_data[KALMAN_FILTER_MAX_STATE_DIM];                                   /**< xhatminus矩阵静态存储区 */
    float u_data[KALMAN_FILTER_MAX_CONTROL_DIM];                                         /**< u矩阵静态存储区 */
    float z_data[KALMAN_FILTER_MAX_MEASUREMENT_DIM];                                     /**< z矩阵静态存储区 */
    float p_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                                     /**< P矩阵静态存储区 */
    float pminus_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                                /**< Pminus矩阵静态存储区 */
    float f_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                                     /**< F矩阵静态存储区 */
    float ft_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                                    /**< FT矩阵静态存储区 */
    float b_data[KALMAN_FILTER_MAX_STATE_DIM * KALMAN_FILTER_MAX_CONTROL_DIM];           /**< B矩阵静态存储区 */
    float h_data[KALMAN_FILTER_MAX_STATE_DIM * KALMAN_FILTER_MAX_MEASUREMENT_DIM];       /**< H矩阵静态存储区 */
    float ht_data[KALMAN_FILTER_MAX_STATE_DIM * KALMAN_FILTER_MAX_MEASUREMENT_DIM];      /**< HT矩阵静态存储区 */
    float q_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                                     /**< Q矩阵静态存储区 */
    float r_data[KALMAN_FILTER_MAX_MEASUREMENT_DIM * KALMAN_FILTER_MAX_MEASUREMENT_DIM]; /**< R矩阵静态存储区 */
    float k_data[KALMAN_FILTER_MAX_STATE_DIM * KALMAN_FILTER_MAX_MEASUREMENT_DIM];       /**< K矩阵静态存储区 */
    float s_data[KALMAN_FILTER_MAX_MEASUREMENT_DIM * KALMAN_FILTER_MAX_MEASUREMENT_DIM]; /**< S矩阵静态存储区 */
    float temp_matrix_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                           /**< 第一矩阵工作区 */
    float temp_matrix1_data[KALMAN_FILTER_MAX_MATRIX_ELEMENTS];                          /**< 第二矩阵工作区 */
    float temp_vector_data[KALMAN_FILTER_MAX_STATE_DIM];                                 /**< 第一向量工作区 */
    float temp_vector1_data[KALMAN_FILTER_MAX_STATE_DIM];                                /**< 第二向量工作区 */
} KalmanFilterInstance;

/**
 * @brief 初始化矩阵描述符
 * @param matrix 待初始化描述符，不允许为空
 * @param rows 行数
 * @param cols 列数
 * @param data 调用者持有的数据区，不允许为空
 * @retval KALMAN_FILTER_STATUS_OK表示成功，其他值表示参数错误
 */
uint8_t Kalman_Matrix_Init(Kalman_Matrix_s* matrix, uint8_t rows, uint8_t cols, float* data);

/** @brief 矩阵加法 @param left 左矩阵 @param right 右矩阵 @param result 结果矩阵 @retval 状态码 */
uint8_t Kalman_Matrix_Add(const Kalman_Matrix_s* left, const Kalman_Matrix_s* right, Kalman_Matrix_s* result);
/** @brief 矩阵减法 @param left 左矩阵 @param right 右矩阵 @param result 结果矩阵 @retval 状态码 */
uint8_t Kalman_Matrix_Subtract(const Kalman_Matrix_s* left, const Kalman_Matrix_s* right, Kalman_Matrix_s* result);
/** @brief 矩阵乘法 @param left 左矩阵 @param right 右矩阵 @param result 结果矩阵 @retval 状态码 */
uint8_t Kalman_Matrix_Multiply(const Kalman_Matrix_s* left, const Kalman_Matrix_s* right, Kalman_Matrix_s* result);
/** @brief 矩阵转置 @param input 输入矩阵 @param result 结果矩阵 @retval 状态码 */
uint8_t Kalman_Matrix_Transpose(const Kalman_Matrix_s* input, Kalman_Matrix_s* result);
/**
 * @brief 对不超过3阶的方阵求逆
 * @param input 输入方阵
 * @param result 逆矩阵输出
 * @retval KALMAN_FILTER_STATUS_OK表示成功，KALMAN_FILTER_STATUS_SINGULAR表示奇异
 */
uint8_t Kalman_Matrix_Inverse(const Kalman_Matrix_s* input, Kalman_Matrix_s* result);

/**
 * @brief 初始化固定容量卡尔曼滤波实例
 * @param instance 调用者持有且已清零的运行实例，不允许为空
 * @param state_dim 状态维数，范围1～6
 * @param control_dim 控制量维数，范围0～3
 * @param measurement_dim 观测量维数，范围1～3
 * @retval KALMAN_FILTER_STATUS_OK表示成功，其他值表示参数或状态错误
 */
uint8_t Kalman_Filter_Init(
    KalmanFilterInstance* instance,
    uint8_t state_dim,
    uint8_t control_dim,
    uint8_t measurement_dim);

/**
 * @brief 执行一次卡尔曼滤波更新
 * @param instance 已初始化滤波实例，不允许为空
 * @retval KALMAN_FILTER_STATUS_OK表示成功，其他值表示矩阵或扩展步骤错误
 */
uint8_t Kalman_Filter_Update(KalmanFilterInstance* instance);

#endif /* KALMAN_FILTER_H */
