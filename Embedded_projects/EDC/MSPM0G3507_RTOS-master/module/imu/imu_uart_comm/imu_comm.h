/**
 ******************************************************************************
 * @file    imu_comm.h
 * @author  Xun Wei
 * @brief   IMU 串口通信模块接口声明
 * @date    2026-07-12
 * @note    本文件属于 module 层，用于封装单个 IMU 串口初始化和协议解析。
 *          本模块通过 BSP UART 接口访问底层串口，不直接依赖芯片寄存器或厂商 SDK。
 ******************************************************************************
 */

#ifndef IMU_COMM_H
#define IMU_COMM_H

#include <stdint.h>

#include "bsp_uart.h"

#define IMU_COMM_BAUDRATE_DEFAULT 115200U  /**< IMU 串口默认波特率，单位 bps */
#define IMU_COMM_ANGLE_SCALE_DEFAULT 1.29F /**< IMU yaw 角度比例因子，raw / scale = deg */
#define IMU_COMM_DPS_SCALE_DEFAULT 100.0F  /**< IMU yaw 角速度比例因子，raw / scale = deg/s */

/**
 * @brief IMU 通信模块返回状态
 */
typedef enum
{
    IMU_COMM_STATUS_OK = 0U,       /**< 操作成功 */
    IMU_COMM_STATUS_ERROR = 1U,    /**< 通用错误 */
    IMU_COMM_STATUS_NULL = 2U,     /**< 指针参数为空 */
    IMU_COMM_STATUS_NOT_INIT = 3U, /**< 模块尚未初始化 */
    IMU_COMM_STATUS_NO_DATA = 4U   /**< 当前没有新数据 */
} IMU_Comm_Status_e;

/**
 * @brief IMU yaw 数据
 */
typedef struct
{
    int16_t angle_raw; /**< 调试期成员：yaw 角度原始值，用于协议解析阶段核对 */
    int16_t dps_raw;   /**< 调试期成员：yaw 角速度原始值，用于协议解析阶段核对 */
    float angle_deg;   /**< yaw 角度，单位 deg，范围 [-180, 180) */
    float dps;         /**< yaw 角速度，单位 deg/s */
} IMU_Comm_Data_s;

/**
 * @brief  初始化 IMU 通信模块
 * @param  tx_pin MCU UART TX 引脚
 * @param  rx_pin MCU UART RX 引脚
 * @retval IMU_COMM_STATUS_OK 表示成功，其他值表示初始化失败
 * @note   模块固定使用 115200 bps，并从 TX/RX 引脚枚举推导 UART 编号。
 */
uint8_t IMU_Comm_Init(uart_tx_pin_enum tx_pin, uart_rx_pin_enum rx_pin);

/**
 * @brief  更新 IMU 通信模块
 * @retval IMU_COMM_STATUS_OK 表示读取并处理完成，其他值表示模块未初始化等错误
 * @note   本函数应由上层任务周期调用，用于从 BSP UART 缓冲区读取字节并推进协议状态机。
 */
uint8_t IMU_Comm_Update(void);

/**
 * @brief  获取最近一次 IMU yaw 数据
 * @param  data 输出数据指针
 * @retval IMU_COMM_STATUS_OK 表示获得新数据，IMU_COMM_STATUS_NO_DATA 表示暂无新数据
 * @note   成功读取后会清除新数据标志；返回的数据为最近一帧通过 CRC 校验的数据。
 */
uint8_t IMU_Comm_Get_Data(IMU_Comm_Data_s* data);

/**
 * @brief  获取最近一次 yaw 角度
 * @retval yaw 角度，单位 deg
 * @note   非必需便捷接口：可由 IMU_Comm_Get_Data() 取得完整数据后替代，接口收束时优先删除。
 */
float IMU_Comm_Get_Angle_Deg(void);

/**
 * @brief  获取最近一次 yaw 角速度
 * @retval yaw 角速度，单位 deg/s
 * @note   非必需便捷接口：可由 IMU_Comm_Get_Data() 取得完整数据后替代，接口收束时优先删除。
 */
float IMU_Comm_Get_Dps(void);

/**
 * @brief  获取成功解析的协议帧计数
 * @retval 成功解析并通过 CRC 校验的帧数量
 * @note   调试期接口：用于上板确认协议解析是否持续工作，正式链路无监控需求时可删除。
 */
uint32_t IMU_Comm_Get_Frame_Count(void);

/**
 * @brief  获取 CRC 错误计数
 * @retval CRC 校验失败的帧数量
 * @note   调试期接口：用于上板判断协议、接线或波特率异常，正式链路无监控需求时可删除。
 */
uint32_t IMU_Comm_Get_Crc_Error_Count(void);

/**
 * @brief  清空 IMU 通信模块运行状态
 * @retval IMU_COMM_STATUS_OK 表示成功
 * @note   调试期接口：用于重新开始协议统计；本函数不反初始化底层 UART，仅清空协议解析状态和统计量。
 */
uint8_t IMU_Comm_Clear(void);

#endif /* IMU_COMM_H */
