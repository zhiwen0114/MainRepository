/**
 ******************************************************************************
 * @file    bsp_can.h
 * @author  Xun Wei
 * @brief   CAN板级通信接口声明
 * @note    本文件属于bsp层，对外提供通用CAN实例、扩展帧发送和接收回调接口。
 *          当前仅支持MSPM0G3507 CANFD0、1 Mbps经典CAN、正常模式和29位扩展帧。
 ******************************************************************************
 */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdint.h>

/**
 * @brief CAN操作状态
 */
typedef enum
{
    CAN_STATUS_OK = 0,       /**< 操作成功 */
    CAN_STATUS_ERROR,        /**< 底层配置或发送失败 */
    CAN_STATUS_TIMEOUT,      /**< 等待硬件状态超时 */
    CAN_STATUS_INVALID_PARAM /**< 输入参数无效 */
} CAN_Status_e;

/**
 * @brief CAN接收帧头
 */
typedef struct
{
    uint32_t id; /**< 29位扩展ID，范围0..0x1FFFFFFF */
    uint8_t dlc; /**< 经典CAN有效数据长度，范围0..8字节 */
} CAN_Rx_Header_s;

struct CANInstance;

/**
 * @brief CAN接收回调函数类型
 * @param instance 触发接收事件的CAN实例指针
 * @note  回调在CANFD0中断上下文执行，禁止阻塞或调用非中断安全接口。
 */
typedef void (*CAN_Callback_Func)(struct CANInstance* instance);

/**
 * @brief CAN实例初始化配置单
 */
typedef struct
{
    uint32_t rx_id;             /**< 软件分发使用的29位扩展ID，范围0..0x1FFFFFFF */
    CAN_Callback_Func callback; /**< 接收回调函数，允许为空 */
    void* owner_id;             /**< 关联的上层对象指针，BSP不拥有其内存，允许为空 */
} CAN_Init_Config_s;

/**
 * @brief CAN运行实例
 * @note  实例由BSP静态池管理，注册成功后在系统生命周期内保持有效。
 */
typedef struct CANInstance
{
    uint32_t rx_id;             /**< 注册的29位扩展接收ID */
    CAN_Rx_Header_s rx_header;  /**< 最近一次匹配接收帧的帧头 */
    uint8_t rx_data[8];         /**< 最近一次匹配接收帧的数据区 */
    uint64_t rx_tick;           /**< 最近一次匹配接收帧时间戳，当前1 Mbps配置下单位us */
    CAN_Callback_Func callback; /**< 接收回调函数，允许为空 */
    void* owner_id;             /**< 关联的上层对象指针，BSP不拥有其内存，允许为空 */
} CANInstance;

/**
 * @brief CAN诊断状态
 */
typedef struct
{
    uint32_t last_interrupt_status; /**< 最近一次MCAN协议中断状态位 */
    uint32_t rx_fifo_lost_count;    /**< RX FIFO0消息丢失累计次数 */
    uint32_t tx_error_count;        /**< MCAN发送错误计数 */
    uint32_t rx_error_count;        /**< MCAN接收错误计数 */
    uint8_t error_passive;          /**< 非0表示控制器处于错误被动状态 */
    uint8_t warning_status;         /**< 非0表示错误计数达到警告阈值 */
    uint8_t bus_off;                /**< 非0表示控制器进入Bus-Off状态 */
    uint8_t last_error_code;        /**< 最近一次经典CAN协议错误码 */
} CAN_Diagnostics_s;

/**
 * @brief 注册一个CAN接收实例
 * @param config CAN实例初始化配置单
 * @retval 成功返回静态实例指针，失败返回空指针
 * @note  首个实例负责初始化固定的CANFD0和1 Mbps经典CAN正常模式。
 */
CANInstance* CAN_Register(const CAN_Init_Config_s* config);

/**
 * @brief 发送一帧29位扩展数据帧
 * @param instance 已注册的CAN实例指针
 * @param ext_id 29位扩展ID，范围0..0x1FFFFFFF
 * @param tx_data 待发送数据，只读且不允许为空
 * @param tx_len 有效数据长度，范围1..8字节
 * @retval CAN操作状态
 * @note  当前使用专用TX Buffer 0；函数在有限轮询时间内等待上一帧提交完成。
 */
CAN_Status_e CAN_Send_Ext(CANInstance* instance, uint32_t ext_id,
                          const uint8_t* tx_data, uint8_t tx_len);

/**
 * @brief 获取CAN控制器诊断状态
 * @param diagnostics 输出诊断结构体，不允许为空
 * @note  读取期间短暂屏蔽中断，输出为调用时刻的诊断快照。
 */
void CAN_Get_Diagnostics(CAN_Diagnostics_s* diagnostics);

#endif /* BSP_CAN_H */
