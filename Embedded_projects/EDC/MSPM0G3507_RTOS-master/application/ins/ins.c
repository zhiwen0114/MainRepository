/**
 ******************************************************************************
 * @file    ins.c
 * @author  Xun Wei
 * @brief   INS应用组合实现
 * @note    保持已通过板上测试的ICM45686、预处理、静态倾角和四元数EKF调用顺序与参数语义。
 ******************************************************************************
 */

#include "ins.h"

#include <stddef.h>
#include <string.h>

#include "bsp_board_config.h"
#include "bsp_rtos.h"
#include "bsp_time.h"
#include "message_center.h"

#define INS_INIT_CALIBRATION_SAMPLE_INTERVAL_MS 2U /**< 初始化阶段静止校准采样间隔，单位ms；800Hz ODR下避免重复读取同一帧 */

_Static_assert(sizeof(INS_Output_s) == 24U, "INS output payload must be 24 bytes");

static INSInstance ins_instance = {0};                       /**< 正式INS应用持有的唯一运行实例 */
static INS_Output_s ins_output = {0};                        /**< 最近一次正式INS输出，同时作为消息发布载荷 */
static MessageCenterPublisherInstance* ins_publisher = NULL; /**< INS话题发布者，由消息中心静态池持有 */

/**
 * @brief  填充已通过板上测试的默认INS配置
 * @param  config 调用者持有的INS配置单，不允许为空
 * @note   板级SPI资源来自bsp_board_config.h；姿态算法参数保持上一阶段测试值不变。
 */
static void INS_Fill_Default_Config(INS_Init_Config_s* config)
{
    config->spi.sck_pin = BSP_BOARD_INS_SPI_SCK_PIN;
    config->spi.mosi_pin = BSP_BOARD_INS_SPI_MOSI_PIN;
    config->spi.miso_pin = BSP_BOARD_INS_SPI_MISO_PIN;
    config->spi.cs_pin = BSP_BOARD_INS_SPI_CS_PIN;
    config->spi.mode = BSP_BOARD_INS_SPI_MODE;
    config->spi.baudrate_hz = BSP_BOARD_INS_SPI_BAUDRATE_HZ;
    config->accel_fsr = ICM45686_ACCEL_FSR_16G;
    config->gyro_fsr = ICM45686_GYRO_FSR_2000DPS;
    config->odr = ICM45686_ODR_800HZ;

    config->preprocess.warmup_sample_count = 100U;
    config->preprocess.calibration_sample_count = 1000U;
    config->preprocess.verification_sample_count = 500U;
    config->preprocess.accel_norm_min_g = 0.9f;
    config->preprocess.accel_norm_max_g = 1.1f;
    config->preprocess.gyro_norm_max_dps = 5.0f;
    config->preprocess.body_axis_map[0].source_axis = IMU_PREPROCESS_AXIS_X;
    config->preprocess.body_axis_map[0].sign = 1;
    config->preprocess.body_axis_map[1].source_axis = IMU_PREPROCESS_AXIS_Y;
    config->preprocess.body_axis_map[1].sign = -1;
    config->preprocess.body_axis_map[2].source_axis = IMU_PREPROCESS_AXIS_Z;
    config->preprocess.body_axis_map[2].sign = -1;

    config->attitude.level_accel_z_sign = -1;
    config->attitude.accel_norm_min_g = 0.8f;
    config->attitude.accel_norm_max_g = 1.2f;

    config->ekf.process_noise_quaternion = 10.0f;
    config->ekf.process_noise_gyro_bias = 0.001f;
    config->ekf.measurement_noise_accel = 1000000.0f;
    config->ekf.fading_factor = 0.9996f;
    config->ekf.accel_lpf_time_constant_s = 0.0f;
    config->ekf.level_accel_z_sign = -1;
    config->ekf.stable_gyro_max_rad_s = 0.3f;
    config->ekf.stable_accel_min_g = 0.95f;
    config->ekf.stable_accel_max_g = 1.05f;
    config->ekf.dt_min_s = 0.0005f;
    config->ekf.dt_max_s = 0.02f;
    config->initial_quaternion[0] = 1.0f;
}

/**
 * @brief  注册一个INS运行实例
 * @param  instance 调用者持有且已清零的运行实例，不允许为空
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval INS_STATUS_OK表示全部依赖注册成功，其他值表示失败层级
 * @note   包含ICM45686复位与启动等待，应在调度器启动前调用。
 */
uint8_t INS_Register(INSInstance* instance, const INS_Init_Config_s* config)
{
    ICM45686_Init_Config_s imu_config = {0};

    if ((instance == NULL) || (config == NULL))
    {
        return INS_STATUS_NULL;
    }
    if (instance->is_initialized != 0U)
    {
        return INS_STATUS_ALREADY_INIT;
    }

    memset(instance, 0, sizeof(*instance));
    instance->diagnostics.spi_register_status = BSP_SPI_STATUS_NOT_INIT;
    instance->diagnostics.imu_register_status = ICM45686_STATUS_NOT_INIT;
    instance->diagnostics.imu_update_status = ICM45686_STATUS_NOT_INIT;
    instance->diagnostics.preprocess_register_status = IMU_PREPROCESS_STATUS_NOT_INIT;
    instance->diagnostics.preprocess_update_status = IMU_PREPROCESS_STATUS_NOT_INIT;
    instance->diagnostics.attitude_register_status = IMU_ATTITUDE_STATUS_NOT_INIT;
    instance->diagnostics.attitude_update_status = IMU_ATTITUDE_STATUS_NOT_INIT;
    instance->diagnostics.ekf_register_status = QUATERNION_EKF_STATUS_NOT_INIT;
    instance->diagnostics.ekf_update_status = QUATERNION_EKF_STATUS_NOT_INIT;

    instance->diagnostics.spi_register_status =
        BSP_SPI_Register(&instance->spi_instance, &config->spi);
    if (instance->diagnostics.spi_register_status != BSP_SPI_STATUS_OK)
    {
        return INS_STATUS_SPI_REGISTER_ERROR;
    }

    imu_config.spi_instance = &instance->spi_instance;
    imu_config.accel_fsr = config->accel_fsr;
    imu_config.gyro_fsr = config->gyro_fsr;
    imu_config.odr = config->odr;
    instance->diagnostics.imu_register_status =
        ICM45686_Register(&instance->imu_instance, &imu_config);
    if (instance->diagnostics.imu_register_status != ICM45686_STATUS_OK)
    {
        return INS_STATUS_IMU_REGISTER_ERROR;
    }

    instance->diagnostics.preprocess_register_status =
        IMU_Preprocess_Register(&instance->preprocess_instance, &config->preprocess);
    if (instance->diagnostics.preprocess_register_status != IMU_PREPROCESS_STATUS_OK)
    {
        return INS_STATUS_PREPROCESS_REGISTER_ERROR;
    }

    instance->diagnostics.attitude_register_status =
        IMU_Attitude_Register(&instance->attitude_instance, &config->attitude);
    if (instance->diagnostics.attitude_register_status != IMU_ATTITUDE_STATUS_OK)
    {
        return INS_STATUS_ATTITUDE_REGISTER_ERROR;
    }

    instance->diagnostics.ekf_register_status = QuaternionEKF_Register(
        &instance->ekf_instance,
        &config->ekf,
        config->initial_quaternion);
    if (instance->diagnostics.ekf_register_status != QUATERNION_EKF_STATUS_OK)
    {
        return INS_STATUS_EKF_REGISTER_ERROR;
    }

    instance->is_initialized = 1U;
    return INS_STATUS_OK;
}

/**
 * @brief  执行一次INS数据采集、预处理和姿态更新
 * @param  instance 已完成注册的运行实例，不允许为空
 * @retval INS_STATUS_OK表示本次组合更新成功，其他值表示失败层级
 * @note   静止校准完成前不执行EKF，但传感器与预处理仍按调用周期更新。
 */
uint8_t INS_Update(INSInstance* instance)
{
    uint64_t current_sample_us = 0U;
    uint64_t ekf_start_us = 0U;
    uint64_t ekf_end_us = 0U;

    if (instance == NULL)
    {
        return INS_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return INS_STATUS_NOT_INIT;
    }

    instance->diagnostics.imu_update_status = ICM45686_Update(&instance->imu_instance);
    if ((instance->diagnostics.imu_update_status != ICM45686_STATUS_OK) || (ICM45686_Get_Data(&instance->imu_instance, &instance->imu_data) != ICM45686_STATUS_OK))
    {
        return INS_STATUS_IMU_UPDATE_ERROR;
    }

    instance->diagnostics.preprocess_update_status = IMU_Preprocess_Update(
        &instance->preprocess_instance,
        instance->imu_data.accel_g,
        instance->imu_data.gyro_dps);
    if ((instance->diagnostics.preprocess_update_status != IMU_PREPROCESS_STATUS_OK) || (IMU_Preprocess_Get_Output(&instance->preprocess_instance, &instance->preprocess_output) != IMU_PREPROCESS_STATUS_OK))
    {
        return INS_STATUS_PREPROCESS_UPDATE_ERROR;
    }

    instance->diagnostics.attitude_update_status = IMU_Attitude_Update(&instance->attitude_instance, instance->preprocess_output.body_accel_g);
    (void)IMU_Attitude_Get_Output(&instance->attitude_instance, &instance->attitude_output);

    instance->output.body_gyro_dps[0] = instance->preprocess_output.body_gyro_dps[0];
    instance->output.body_gyro_dps[1] = instance->preprocess_output.body_gyro_dps[1];
    instance->output.body_gyro_dps[2] = instance->preprocess_output.body_gyro_dps[2];

    if (instance->preprocess_output.calibration_complete != 0U)
    {
        current_sample_us = BSP_Time_Get_Us();
        if (instance->previous_sample_us != 0U)
        {
            instance->diagnostics.ekf_dt_s = (float)(current_sample_us - instance->previous_sample_us) * 0.000001f;
            ekf_start_us = BSP_Time_Get_Us();
            instance->diagnostics.ekf_update_status =
                QuaternionEKF_Update(&instance->ekf_instance, instance->preprocess_output.body_gyro_dps,
                                     instance->preprocess_output.body_accel_g, instance->diagnostics.ekf_dt_s);
            ekf_end_us = BSP_Time_Get_Us();
            instance->diagnostics.ekf_update_time_us = (uint32_t)(ekf_end_us - ekf_start_us);
            if (instance->diagnostics.ekf_update_time_us > instance->diagnostics.ekf_max_update_time_us)
            {
                instance->diagnostics.ekf_max_update_time_us = instance->diagnostics.ekf_update_time_us;
            }

            if ((instance->diagnostics.ekf_update_status != QUATERNION_EKF_STATUS_OK) || (QuaternionEKF_Get_Output(&instance->ekf_instance, &instance->ekf_output) != QUATERNION_EKF_STATUS_OK))
            {
                instance->previous_sample_us = current_sample_us;
                return INS_STATUS_EKF_UPDATE_ERROR;
            }

            instance->output.yaw_total_deg = instance->ekf_output.yaw_total_deg;
            instance->output.pitch_deg = instance->ekf_output.pitch_deg;
            instance->output.roll_deg = instance->ekf_output.roll_deg;
            instance->diagnostics.output_ready = 1U;
        }
        instance->previous_sample_us = current_sample_us;
    }

    return INS_STATUS_OK;
}

/**
 * @brief  获取最近一次正式INS输出
 * @param  instance 已完成注册的运行实例，不允许为空
 * @param  output 调用者持有的输出结构，不允许为空
 * @retval INS_STATUS_OK表示复制成功，INS_STATUS_OUTPUT_NOT_READY表示尚未完成首次EKF更新
 */
uint8_t INS_Get_Output(const INSInstance* instance, INS_Output_s* output)
{
    if ((instance == NULL) || (output == NULL))
    {
        return INS_STATUS_NULL;
    }
    if (instance->is_initialized == 0U)
    {
        return INS_STATUS_NOT_INIT;
    }
    if (instance->diagnostics.output_ready == 0U)
    {
        return INS_STATUS_OUTPUT_NOT_READY;
    }

    *output = instance->output;
    return INS_STATUS_OK;
}

/**
 * @brief  获取最近一次INS运行诊断
 * @param  instance INS运行实例，不允许为空
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval INS_STATUS_OK表示复制成功，其他值表示参数错误
 */
uint8_t INS_Get_Diagnostics(const INSInstance* instance, INS_Diagnostics_s* diagnostics)
{
    if ((instance == NULL) || (diagnostics == NULL))
    {
        return INS_STATUS_NULL;
    }

    *diagnostics = instance->diagnostics;
    return INS_STATUS_OK;
}

/**
 * @brief  初始化正式INS应用并完成阻塞式静止校准
 * @retval INS_STATUS_OK表示注册、1100个预热与连续静止校准样本、首次姿态发布全部成功
 * @retval 其他值表示对应注册、采集、姿态更新或消息发布阶段失败
 * @note   必须在消息中心初始化之后、注册表冻结和RTOS任务创建之前调用；
 *         初始化阶段按2ms间隔轮询，完成100个预热样本和1000个连续静止校准样本后，
 *         再完成首次EKF更新并发布第一帧姿态。校准期间检测到运动会延长阻塞时间。
 */
uint8_t INS_Init(void)
{
    INS_Init_Config_s config = {0};
    uint8_t status = INS_STATUS_OK;

    INS_Fill_Default_Config(&config);
    status = INS_Register(&ins_instance, &config);
    if (status != INS_STATUS_OK)
    {
        return status;
    }

    if (MessageCenter_Register_Publisher(
            INS_MESSAGE_TOPIC_NAME,
            (uint16_t)sizeof(ins_output),
            &ins_publisher)
        != MESSAGE_CENTER_STATUS_OK)
    {
        return INS_STATUS_MESSAGE_PUBLISH_ERROR;
    }

    for (;;)
    {
        status = INS_Update(&ins_instance);
        if (status != INS_STATUS_OK)
        {
            return status;
        }

        status = INS_Get_Output(&ins_instance, &ins_output);
        if (status == INS_STATUS_OK)
        {
            break;
        }
        if (status != INS_STATUS_OUTPUT_NOT_READY)
        {
            return status;
        }

        BSP_RTOS_Delay_Ms(INS_INIT_CALIBRATION_SAMPLE_INTERVAL_MS);
    }

    if (MessageCenter_Publish(
            ins_publisher,
            &ins_output,
            (uint16_t)sizeof(ins_output))
        != MESSAGE_CENTER_STATUS_OK)
    {
        return INS_STATUS_MESSAGE_PUBLISH_ERROR;
    }

    /*
     * 初始化返回到调度器启动之间的耗时不属于EKF真实采样周期。
     * 清空时间基准，使INS任务首轮只重新建立时间戳，避免把启动间隙输入EKF。
     */
    ins_instance.previous_sample_us = 0U;
    return INS_STATUS_OK;
}

/**
 * @brief  执行一次正式INS应用更新
 * @retval INS_STATUS_OK表示本次有效姿态已经成功发布，INS_STATUS_OUTPUT_NOT_READY表示零偏校准
 *         或首次EKF更新尚未完成，其他值表示对应处理阶段失败
 * @note   完成IMU轮询、姿态解算、数据整合和消息发布，由RTOS任务按10ms周期调用。
 */
uint8_t INS_Task(void)
{
    uint8_t status = INS_STATUS_OK;

    if (ins_instance.is_initialized == 0U)
    {
        return INS_STATUS_NOT_INIT;
    }
    if (ins_publisher == NULL)
    {
        return INS_STATUS_MESSAGE_PUBLISH_ERROR;
    }

    status = INS_Update(&ins_instance);
    if (status != INS_STATUS_OK)
    {
        return status;
    }

    status = INS_Get_Output(&ins_instance, &ins_output);
    if (status != INS_STATUS_OK)
    {
        return status;
    }

    if (MessageCenter_Publish(ins_publisher, &ins_output, (uint16_t)sizeof(ins_output)) != MESSAGE_CENTER_STATUS_OK)
    {
        return INS_STATUS_MESSAGE_PUBLISH_ERROR;
    }

    return INS_STATUS_OK;
}
