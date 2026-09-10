/**
 ******************************************************************************
 * @file    ins.h
 * @author  Xun Wei
 * @brief   INS应用组合结构体与接口声明
 * @note    本文件属于application层，组合ICM45686、IMU预处理、静态倾角与四元数EKF。
 *          实例应由单一任务按固定周期更新，禁止在中断上下文中调用。
 ******************************************************************************
 */

#ifndef INS_H
#define INS_H

#include <stdint.h>

#include "QuaternionEKF.h"
#include "bsp_spi.h"
#include "icm45686.h"
#include "imu_attitude.h"
#include "imu_preprocess.h"
#include "robot_def.h"

/**
 * @brief INS应用接口状态码
 */
typedef enum
{
    INS_STATUS_OK = 0U,                        /**< 操作成功 */
    INS_STATUS_NULL = 1U,                      /**< 实例、配置或输出指针为空 */
    INS_STATUS_ALREADY_INIT = 2U,              /**< 同一运行实例被重复注册 */
    INS_STATUS_SPI_REGISTER_ERROR = 3U,        /**< SPI BSP实例注册失败 */
    INS_STATUS_IMU_REGISTER_ERROR = 4U,        /**< ICM45686注册失败 */
    INS_STATUS_PREPROCESS_REGISTER_ERROR = 5U, /**< IMU预处理实例注册失败 */
    INS_STATUS_ATTITUDE_REGISTER_ERROR = 6U,   /**< 静态倾角实例注册失败 */
    INS_STATUS_EKF_REGISTER_ERROR = 7U,        /**< 四元数EKF实例注册失败 */
    INS_STATUS_NOT_INIT = 8U,                  /**< INS实例尚未完成注册 */
    INS_STATUS_IMU_UPDATE_ERROR = 9U,          /**< ICM45686轮询或数据获取失败 */
    INS_STATUS_PREPROCESS_UPDATE_ERROR = 10U,  /**< IMU预处理更新或输出获取失败 */
    INS_STATUS_EKF_UPDATE_ERROR = 11U,         /**< EKF更新或输出获取失败 */
    INS_STATUS_OUTPUT_NOT_READY = 12U,         /**< 静止校准或首次EKF更新尚未完成 */
    INS_STATUS_MESSAGE_PUBLISH_ERROR = 13U     /**< INS消息发布者无效或消息发布失败 */
} INS_Status_e;

/**
 * @brief INS初始化配置单
 */
typedef struct
{
    BSP_SPI_Init_Config_s spi;               /**< ICM45686使用的SPI设备配置 */
    ICM45686_Accel_FSR_e accel_fsr;          /**< ICM45686加速度满量程 */
    ICM45686_Gyro_FSR_e gyro_fsr;            /**< ICM45686角速度满量程 */
    ICM45686_ODR_e odr;                      /**< ICM45686低噪声模式输出数据率 */
    IMU_Preprocess_Init_Config_s preprocess; /**< 静止校准、零偏修正及机体轴映射配置 */
    IMU_Attitude_Init_Config_s attitude;     /**< 静态加速度倾角配置 */
    QuaternionEKF_Init_Config_s ekf;         /**< 四元数EKF配置 */
    float initial_quaternion[4];             /**< 初始四元数，顺序w/x/y/z */
} INS_Init_Config_s;

/**
 * @brief INS运行诊断快照
 */
typedef struct
{
    float ekf_dt_s;                     /**< 最近一次EKF输入周期，单位s */
    uint32_t ekf_update_time_us;        /**< 最近一次EKF运算耗时，单位us */
    uint32_t ekf_max_update_time_us;    /**< EKF运算最大耗时，单位us */
    uint8_t spi_register_status;        /**< 最近一次SPI BSP注册状态 */
    uint8_t imu_register_status;        /**< 最近一次ICM45686注册状态 */
    uint8_t imu_update_status;          /**< 最近一次ICM45686更新状态 */
    uint8_t preprocess_register_status; /**< 最近一次预处理注册状态 */
    uint8_t preprocess_update_status;   /**< 最近一次预处理更新状态 */
    uint8_t attitude_register_status;   /**< 最近一次静态倾角注册状态 */
    uint8_t attitude_update_status;     /**< 最近一次静态倾角更新状态 */
    uint8_t ekf_register_status;        /**< 最近一次EKF注册状态 */
    uint8_t ekf_update_status;          /**< 最近一次EKF更新状态 */
    uint8_t output_ready;               /**< 0表示正式输出尚未就绪，非0表示可读取 */
} INS_Diagnostics_s;

/**
 * @brief INS运行实例
 * @note  调用者持有实例存储；外部只能通过公开接口访问输出和诊断，禁止并发更新。
 */
typedef struct
{
    BSP_SPIInstance spi_instance;               /**< INS持有的SPI BSP运行实例 */
    ICM45686Instance imu_instance;              /**< ICM45686运行实例 */
    IMU_PreprocessInstance preprocess_instance; /**< IMU预处理运行实例 */
    IMU_AttitudeInstance attitude_instance;     /**< 静态倾角运行实例 */
    QuaternionEKFInstance ekf_instance;         /**< 四元数EKF运行实例 */
    ICM45686_Data_s imu_data;                   /**< 最近一次有效ICM45686数据 */
    IMU_Preprocess_Output_s preprocess_output;  /**< 最近一次有效预处理输出 */
    IMU_Attitude_Output_s attitude_output;      /**< 最近一次静态倾角输出 */
    QuaternionEKF_Output_s ekf_output;          /**< 最近一次有效EKF输出 */
    INS_Output_s output;                        /**< 最近一次正式INS输出 */
    INS_Diagnostics_s diagnostics;              /**< 最近一次运行诊断快照 */
    uint64_t previous_sample_us;                /**< 上一次EKF输入样本时间戳，单位us */
    uint8_t is_initialized;                     /**< 0表示未初始化，非0表示可更新 */
} INSInstance;

/**
 * @brief  注册一个INS运行实例
 * @param  instance 调用者持有且已清零的运行实例，不允许为空
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @retval INS_STATUS_OK表示全部依赖注册成功，其他值表示失败层级
 * @note   包含ICM45686复位与启动等待，应在调度器启动前调用，禁止在中断上下文调用。
 */
uint8_t INS_Register(INSInstance* instance, const INS_Init_Config_s* config);

/**
 * @brief  执行一次INS数据采集、预处理和姿态更新
 * @param  instance 已完成注册的运行实例，不允许为空
 * @retval INS_STATUS_OK表示本次组合更新成功，其他值表示失败层级
 * @note   应由同一任务按固定周期调用；静止校准完成前仍返回成功，但正式输出保持未就绪。
 */
uint8_t INS_Update(INSInstance* instance);

/**
 * @brief  获取最近一次正式INS输出
 * @param  instance 已完成注册的运行实例，不允许为空
 * @param  output 调用者持有的输出结构，不允许为空
 * @retval INS_STATUS_OK表示复制成功，INS_STATUS_OUTPUT_NOT_READY表示尚未完成首次EKF更新
 */
uint8_t INS_Get_Output(const INSInstance* instance, INS_Output_s* output);

/**
 * @brief  获取最近一次INS运行诊断
 * @param  instance INS运行实例，不允许为空
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval INS_STATUS_OK表示复制成功，其他值表示参数错误
 */
uint8_t INS_Get_Diagnostics(const INSInstance* instance, INS_Diagnostics_s* diagnostics);

/**
 * @brief  初始化正式INS应用并完成阻塞式静止校准
 * @retval INS_STATUS_OK表示注册、1100个预热与连续静止校准样本、首次姿态发布全部成功
 * @retval 其他值表示对应注册、采集、姿态更新或消息发布阶段失败
 * @note   本函数持有并注册默认INS实例及"ins"消息发布者，按2ms间隔完成100个预热样本和
 *         1000个连续静止校准样本；必须在消息中心初始化之后、注册表冻结和RTOS任务创建之前调用。
 *         调用期间会阻塞，检测到运动会清空连续校准窗口并延长返回时间。
 */
uint8_t INS_Init(void);

/**
 * @brief  执行一次正式INS应用更新
 * @retval INS_STATUS_OK表示本次有效姿态已经成功发布，INS_STATUS_OUTPUT_NOT_READY表示零偏校准
 *         或首次EKF更新尚未完成，其他值表示对应处理阶段失败
 * @note   本函数完成IMU轮询、姿态解算、数据整合和消息发布，由RTOS任务按10ms周期调用；
 *         返回成功可作为INS运行期看门狗的喂狗条件。
 */
uint8_t INS_Task(void);

#endif /* INS_H */
