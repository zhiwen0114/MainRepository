/**
 ******************************************************************************
 * @file    msp_motor_driver.h
 * @author  Xun Wei
 * @brief   MSP串口电机驱动板收发结构体与接口声明
 * @note    本文件属于module层，通过UART BSP收发驱动板Modbus-RTU数据。
 *          接收端只消费DMA完成块，不要求DMA块边界与21字节反馈帧边界一致。
 ******************************************************************************
 */

#ifndef MSP_MOTOR_DRIVER_H
#define MSP_MOTOR_DRIVER_H

#include <stdint.h>

#include "bsp_uart.h"

#define MSP_MOTOR_DRIVER_MOTOR_COUNT 4U          /**< 驱动板固定电机数量 */
#define MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE 21U /**< 主动反馈帧固定长度，单位byte */

/**
 * @brief MSP串口电机驱动板返回状态
 */
typedef enum
{
    MSP_MOTOR_DRIVER_STATUS_OK = 0U,             /**< 操作成功 */
    MSP_MOTOR_DRIVER_STATUS_NULL = 1U,           /**< 输入或输出指针为空 */
    MSP_MOTOR_DRIVER_STATUS_INVALID = 2U,        /**< 参数、实例或电机编号非法 */
    MSP_MOTOR_DRIVER_STATUS_NOT_INIT = 3U,       /**< module尚未完成注册 */
    MSP_MOTOR_DRIVER_STATUS_NO_FEEDBACK = 4U,    /**< 尚未收到CRC正确的反馈帧 */
    MSP_MOTOR_DRIVER_STATUS_TRANSMIT_FAILED = 5U /**< UART BSP未能完成发送调用 */
} MSPMotorDriver_Status_e;

/**
 * @brief MSP串口电机驱动板初始化配置单
 */
typedef struct
{
    BSP_UART_Init_Config_s uart_config; /**< UART BSP配置；callback必须为空，由module注册DMA完成回调 */
} MSPMotorDriver_Init_Config_s;

/**
 * @brief 驱动板最近一次有效反馈
 */
typedef struct
{
    int16_t encoder_count[MSP_MOTOR_DRIVER_MOTOR_COUNT]; /**< 电机1..4累计编码器协议原始值；大端有符号16位，单位及回绕范围由驱动板定义 */
    int16_t speed[MSP_MOTOR_DRIVER_MOTOR_COUNT];         /**< 电机1..4速度协议原始值；大端有符号16位，有效范围-50..50，物理单位未定义 */
    uint32_t sequence;                                   /**< 有效反馈序号，从1开始；每解析一个CRC正确帧递增1，允许上层发现跳过的中间反馈 */
} MSPMotorDriver_Feedback_s;

/**
 * @brief 驱动板接收诊断统计
 */
typedef struct
{
    uint32_t dma_callback_count;      /**< 已消费的DMA完成块数量 */
    uint32_t valid_frame_count;       /**< CRC正确并已发布的21字节反馈帧数量 */
    uint32_t discarded_byte_count;    /**< 搜索包头或CRC失败重同步时丢弃的原始字节数量 */
    uint32_t search_crc_reject_count; /**< 首次同步前包头候选CRC失败数量 */
    uint32_t crc_error_count;         /**< 首次同步后完整候选帧CRC失败数量 */
    uint32_t sync_loss_count;         /**< 已同步状态因CRC失败而丢失的次数 */
    uint16_t last_calculated_crc;     /**< 最近完整候选帧前19字节的CRC16/Modbus计算值 */
    uint16_t last_received_crc;       /**< 最近完整候选帧携带的CRC值，按CRC_L和CRC_H组合 */
    uint8_t is_synchronized;          /**< 1表示最近完整候选帧CRC正确，0表示尚未同步或已失步 */
} MSPMotorDriver_Receive_Statistics_s;

/**
 * @brief MSP串口电机驱动板运行实例前向声明
 */
typedef struct MSPMotorDriverInstance MSPMotorDriverInstance;

/**
 * @brief  注册唯一MSP串口电机驱动板实例
 * @param  config module初始化配置单，只在调用期间读取
 * @retval 成功时返回静态实例指针；参数非法、重复注册或UART BSP注册失败时返回空指针
 * @note   当前module只支持一个驱动板实例；应在全局中断关闭且调度器启动前调用。
 *         module会覆盖UART BSP配置中的callback，调用者必须将该字段配置为空。
 */
MSPMotorDriverInstance* MSPMotorDriver_Register(const MSPMotorDriver_Init_Config_s* config);

/**
 * @brief  发送驱动板进入闭环指令
 * @param  instance 驱动板运行实例指针
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示发送调用成功，其他值表示实例或UART发送错误
 * @note   本函数通过UART BSP阻塞发送固定8字节指令，只允许在任务上下文调用；
 *         module不提供发送互斥，多个任务使用时必须由上层串行化调用。
 */
uint8_t MSPMotorDriver_Enter_Closed_Loop(MSPMotorDriverInstance* instance);

/**
 * @brief  同时设置四个电机的速度
 * @param  instance 驱动板运行实例指针
 * @param  speed 电机1..4速度协议原始值数组，有效范围-50..50，按大端有符号16位发送，只在调用期间读取
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示发送调用成功，其他值表示参数、实例或UART发送错误
 * @note   本函数通过UART BSP阻塞发送17字节指令，只允许在任务上下文调用；
 *         module不执行速度限幅，调用者必须保证每路速度处于-50..50；
 *         module不提供发送互斥，多个任务使用时必须由上层串行化调用。
 */
uint8_t MSPMotorDriver_Set_Four_Speeds(MSPMotorDriverInstance* instance, const int16_t speed[MSP_MOTOR_DRIVER_MOTOR_COUNT]);

/**
 * @brief  读取最近一次CRC正确的驱动板反馈
 * @param  instance 驱动板运行实例指针
 * @param  feedback 反馈输出指针，由调用者持有存储
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示成功，NO_FEEDBACK表示尚无有效帧，其他值表示参数或实例错误
 * @note   本函数短暂进入临界区取得一致快照；高频上层可比较sequence判断本周期是否出现新反馈。
 */
uint8_t MSPMotorDriver_Get_Latest_Feedback(MSPMotorDriverInstance* instance, MSPMotorDriver_Feedback_s* feedback);

/**
 * @brief  读取驱动板接收诊断统计
 * @param  instance 驱动板运行实例指针
 * @param  statistics 统计输出指针，由调用者持有存储
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示成功，其他值表示参数或实例错误
 * @note   本函数短暂进入临界区，返回调用时刻的一致统计快照。
 */
uint8_t MSPMotorDriver_Get_Receive_Statistics(MSPMotorDriverInstance* instance, MSPMotorDriver_Receive_Statistics_s* statistics);

#endif /* MSP_MOTOR_DRIVER_H */
