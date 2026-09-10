/**
 ******************************************************************************
 * @file    imu_comm.c
 * @author  Xun Wei
 * @brief   IMU 串口通信模块实现
 * @note    当前实现为单例模块，通过 BSP UART 读取 IMU 原始串口数据并解析 yaw 数据。
 ******************************************************************************
 */

#include "imu_comm.h"

#include <string.h>

#define IMU_COMM_FRAME_HEADER 0x0AU     /**< IMU 协议帧头 */
#define IMU_COMM_FRAME_CMD 0x03U        /**< IMU 协议命令字 */
#define IMU_COMM_FRAME_LEN 0x04U        /**< IMU 协议数据长度 */
#define IMU_COMM_FRAME_SIZE 9U          /**< IMU 协议总帧长，单位 byte */
#define IMU_COMM_CRC_DATA_SIZE 7U       /**< 参与 CRC16 校验的数据长度，单位 byte */
#define IMU_COMM_CRC_INIT 0xFFFFU       /**< CRC16 初值 */
#define IMU_COMM_CRC_POLYNOMIAL 0xA001U /**< CRC16 多项式 */

/**
 * @brief IMU 协议解析状态
 */
typedef enum
{
    IMU_COMM_PARSE_WAIT_HEADER = 0U, /**< 等待帧头 0x0A */
    IMU_COMM_PARSE_WAIT_CMD = 1U,    /**< 等待命令字 0x03 */
    IMU_COMM_PARSE_WAIT_LEN = 2U,    /**< 等待数据长度 0x04 */
    IMU_COMM_PARSE_WAIT_PAYLOAD = 3U /**< 接收剩余数据和 CRC */
} IMU_Comm_Parse_State_e;

/**
 * @brief IMU 通信模块单例运行实例
 */
typedef struct
{
    BSP_UARTInstance* uart_instance;    /**< 底层 BSP UART 实例 */
    IMU_Comm_Data_s data;               /**< 最近一次有效 yaw 数据 */
    uint8_t frame[IMU_COMM_FRAME_SIZE]; /**< 协议帧缓冲区 */
    uint8_t frame_index;                /**< 当前帧缓冲写入位置 */
    uint8_t is_initialized;             /**< 1 表示模块已初始化，0 表示未初始化 */
    uint8_t has_new_data;               /**< 1 表示存在未被上层取走的新数据 */
    IMU_Comm_Parse_State_e parse_state; /**< 当前协议解析状态 */
    uint32_t frame_count;               /**< 调试期成员：成功解析帧计数，用于上板观察 */
    uint32_t crc_error_count;           /**< 调试期成员：CRC 校验失败计数，用于协议异常定位 */
    uint32_t resync_count;              /**< 调试期成员：重同步丢弃字节计数，用于观察串口流错位情况 */
} IMU_Comm_Instance_s;

static IMU_Comm_Instance_s imu_comm = {0}; /**< IMU 通信单例实例 */

/**
 * @brief  计算 CRC16
 * @param  data 数据指针
 * @param  len 数据长度，单位 byte
 * @retval CRC16 计算结果
 * @note   算法与 STM32 例程保持一致，初值 0xFFFF，多项式 0xA001。
 */
static uint16_t IMU_Comm_Calc_CRC16(const uint8_t* data, uint16_t len)
{
    uint16_t crc = IMU_COMM_CRC_INIT;
    uint16_t i = 0U;
    uint8_t j = 0U;

    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (j = 0U; j < 8U; j++)
        {
            if ((crc & 0x0001U) != 0U)
            {
                crc = (uint16_t)((crc >> 1U) ^ IMU_COMM_CRC_POLYNOMIAL);
            } else
            {
                crc = (uint16_t)(crc >> 1U);
            }
        }
    }

    return crc;
}

/**
 * @brief  将角度归一化到 [-180, 180)
 * @param  deg 输入角度，单位 deg
 * @retval 归一化后的角度，单位 deg
 */
static float IMU_Comm_Wrap_Angle_180(float deg)
{
    while (deg >= 180.0F)
    {
        deg -= 360.0F;
    }

    while (deg < -180.0F)
    {
        deg += 360.0F;
    }

    return deg;
}

/**
 * @brief  获取 UART 引脚枚举中携带的 UART 编号
 * @param  pin_value UART TX 或 RX 引脚枚举值
 * @retval UART 编号
 */
static uint8_t IMU_Comm_Get_Pin_UART_Index(uint32_t pin_value)
{
    return (uint8_t)((pin_value >> UART_INDEX_OFFSET) & UART_INDEX_MASK);
}

/**
 * @brief  检查 TX/RX 引脚是否属于同一路 UART
 * @param  tx_pin MCU UART TX 引脚
 * @param  rx_pin MCU UART RX 引脚
 * @param  uart_index 输出 UART 编号指针
 * @retval 1 表示合法，0 表示非法
 */
static uint8_t IMU_Comm_Is_Pin_Config_Valid(
    uart_tx_pin_enum tx_pin,
    uart_rx_pin_enum rx_pin,
    uart_index_enum* uart_index)
{
    uint8_t tx_uart_index = IMU_Comm_Get_Pin_UART_Index((uint32_t)tx_pin);
    uint8_t rx_uart_index = IMU_Comm_Get_Pin_UART_Index((uint32_t)rx_pin);

    if ((uart_index == NULL) || (tx_uart_index != rx_uart_index) || (tx_uart_index >= UART_NUM))
    {
        return 0U;
    }

    *uart_index = (uart_index_enum)tx_uart_index;

    return 1U;
}

/**
 * @brief  清空协议解析状态
 */
static void IMU_Comm_Reset_Parse_State(void)
{
    imu_comm.parse_state = IMU_COMM_PARSE_WAIT_HEADER;
    imu_comm.frame_index = 0U;
    memset(imu_comm.frame, 0, sizeof(imu_comm.frame));
}

/**
 * @brief  提交一帧完整协议数据
 * @note   本函数在帧长达到 9 字节后调用，负责 CRC 校验和数据转换。
 */
static void IMU_Comm_Commit_Frame(void)
{
    uint16_t crc_calc = IMU_Comm_Calc_CRC16(imu_comm.frame, IMU_COMM_CRC_DATA_SIZE);
    uint16_t crc_recv = (uint16_t)imu_comm.frame[7] | ((uint16_t)imu_comm.frame[8] << 8U);
    int16_t angle_raw = 0;
    int16_t dps_raw = 0;

    if (crc_calc != crc_recv)
    {
        imu_comm.crc_error_count++;
        return;
    }

    angle_raw = (int16_t)(((uint16_t)imu_comm.frame[3] << 8U) | imu_comm.frame[4]);
    dps_raw = (int16_t)(((uint16_t)imu_comm.frame[5] << 8U) | imu_comm.frame[6]);

    imu_comm.data.angle_raw = angle_raw;
    imu_comm.data.dps_raw = dps_raw;
    imu_comm.data.angle_deg = IMU_Comm_Wrap_Angle_180((float)angle_raw / IMU_COMM_ANGLE_SCALE_DEFAULT);
    imu_comm.data.dps = (float)dps_raw / IMU_COMM_DPS_SCALE_DEFAULT;
    imu_comm.has_new_data = 1U;
    imu_comm.frame_count++;
}

/**
 * @brief  输入一个原始字节并推进协议状态机
 * @param  data UART 原始字节
 */
static void IMU_Comm_Parse_Byte(uint8_t data)
{
    switch (imu_comm.parse_state)
    {
    case IMU_COMM_PARSE_WAIT_HEADER: {
        if (data == IMU_COMM_FRAME_HEADER)
        {
            imu_comm.frame_index = 0U;
            imu_comm.frame[imu_comm.frame_index] = data;
            imu_comm.frame_index++;
            imu_comm.parse_state = IMU_COMM_PARSE_WAIT_CMD;
        } else
        {
            imu_comm.resync_count++;
        }
    }
    break;

    case IMU_COMM_PARSE_WAIT_CMD: {
        if (data == IMU_COMM_FRAME_CMD)
        {
            imu_comm.frame[imu_comm.frame_index] = data;
            imu_comm.frame_index++;
            imu_comm.parse_state = IMU_COMM_PARSE_WAIT_LEN;
        } else
        {
            IMU_Comm_Reset_Parse_State();
        }
    }
    break;

    case IMU_COMM_PARSE_WAIT_LEN: {
        if (data == IMU_COMM_FRAME_LEN)
        {
            imu_comm.frame[imu_comm.frame_index] = data;
            imu_comm.frame_index++;
            imu_comm.parse_state = IMU_COMM_PARSE_WAIT_PAYLOAD;
        } else
        {
            IMU_Comm_Reset_Parse_State();
        }
    }
    break;

    case IMU_COMM_PARSE_WAIT_PAYLOAD: {
        imu_comm.frame[imu_comm.frame_index] = data;
        imu_comm.frame_index++;
        if (imu_comm.frame_index >= IMU_COMM_FRAME_SIZE)
        {
            IMU_Comm_Commit_Frame();
            IMU_Comm_Reset_Parse_State();
        }
    }
    break;

    default: {
        IMU_Comm_Reset_Parse_State();
    }
    break;
    }
}

/**
 * @brief  初始化 IMU 通信模块
 * @param  tx_pin MCU UART TX 引脚
 * @param  rx_pin MCU UART RX 引脚
 * @retval IMU_COMM_STATUS_OK 表示成功，其他值表示初始化失败
 * @note   模块固定使用 115200 bps，并从 TX/RX 引脚枚举推导 UART 编号。
 */
uint8_t IMU_Comm_Init(uart_tx_pin_enum tx_pin, uart_rx_pin_enum rx_pin)
{
    uart_index_enum uart_index = UART_0;
    BSP_UART_Init_Config_s uart_config = {0};

    if (imu_comm.is_initialized != 0U)
    {
        return IMU_COMM_STATUS_OK;
    }

    if (IMU_Comm_Is_Pin_Config_Valid(tx_pin, rx_pin, &uart_index) == 0U)
    {
        return IMU_COMM_STATUS_ERROR;
    }

    uart_config.uart_index = uart_index;
    uart_config.baudrate = IMU_COMM_BAUDRATE_DEFAULT;
    uart_config.tx_pin = tx_pin;
    uart_config.rx_pin = rx_pin;
    uart_config.callback = NULL;

    imu_comm.uart_instance = BSP_UART_Register(&uart_config);
    if (imu_comm.uart_instance == NULL)
    {
        return IMU_COMM_STATUS_ERROR;
    }

    IMU_Comm_Reset_Parse_State();
    imu_comm.data.angle_raw = 0;
    imu_comm.data.dps_raw = 0;
    imu_comm.data.angle_deg = 0.0F;
    imu_comm.data.dps = 0.0F;
    imu_comm.has_new_data = 0U;
    imu_comm.frame_count = 0U;
    imu_comm.crc_error_count = 0U;
    imu_comm.resync_count = 0U;
    imu_comm.is_initialized = 1U;

    return IMU_COMM_STATUS_OK;
}

/**
 * @brief  更新 IMU 通信模块
 * @retval IMU_COMM_STATUS_OK 表示读取并处理完成，其他值表示模块未初始化等错误
 * @note   本函数应由上层任务周期调用，用于从 BSP UART 缓冲区读取字节并推进协议状态机。
 */
uint8_t IMU_Comm_Update(void)
{
    uint8_t data = 0U;

    if (imu_comm.is_initialized == 0U)
    {
        return IMU_COMM_STATUS_NOT_INIT;
    }

    while (BSP_UART_Read_Byte(imu_comm.uart_instance, &data) == BSP_UART_STATUS_OK)
    {
        IMU_Comm_Parse_Byte(data);
    }

    return IMU_COMM_STATUS_OK;
}

/**
 * @brief  获取最近一次 IMU yaw 数据
 * @param  data 输出数据指针
 * @retval IMU_COMM_STATUS_OK 表示获得新数据，IMU_COMM_STATUS_NO_DATA 表示暂无新数据
 * @note   成功读取后会清除新数据标志；返回的数据为最近一帧通过 CRC 校验的数据。
 */
uint8_t IMU_Comm_Get_Data(IMU_Comm_Data_s* data)
{
    if (data == NULL)
    {
        return IMU_COMM_STATUS_NULL;
    }

    if (imu_comm.is_initialized == 0U)
    {
        return IMU_COMM_STATUS_NOT_INIT;
    }

    if (imu_comm.has_new_data == 0U)
    {
        return IMU_COMM_STATUS_NO_DATA;
    }

    *data = imu_comm.data;
    imu_comm.has_new_data = 0U;

    return IMU_COMM_STATUS_OK;
}

/**
 * @brief  获取最近一次 yaw 角度
 * @retval yaw 角度，单位 deg
 */
float IMU_Comm_Get_Angle_Deg(void)
{
    return imu_comm.data.angle_deg;
}

/**
 * @brief  获取最近一次 yaw 角速度
 * @retval yaw 角速度，单位 deg/s
 */
float IMU_Comm_Get_Dps(void)
{
    return imu_comm.data.dps;
}

/**
 * @brief  获取成功解析的协议帧计数
 * @retval 成功解析并通过 CRC 校验的帧数量
 */
uint32_t IMU_Comm_Get_Frame_Count(void)
{
    return imu_comm.frame_count;
}

/**
 * @brief  获取 CRC 错误计数
 * @retval CRC 校验失败的帧数量
 */
uint32_t IMU_Comm_Get_Crc_Error_Count(void)
{
    return imu_comm.crc_error_count;
}

/**
 * @brief  清空 IMU 通信模块运行状态
 * @retval IMU_COMM_STATUS_OK 表示成功
 * @note   本函数不反初始化底层 UART，仅清空协议解析状态和统计量。
 */
uint8_t IMU_Comm_Clear(void)
{
    IMU_Comm_Reset_Parse_State();
    imu_comm.data.angle_raw = 0;
    imu_comm.data.dps_raw = 0;
    imu_comm.data.angle_deg = 0.0F;
    imu_comm.data.dps = 0.0F;
    imu_comm.has_new_data = 0U;
    imu_comm.frame_count = 0U;
    imu_comm.crc_error_count = 0U;
    imu_comm.resync_count = 0U;

    if (imu_comm.uart_instance != NULL)
    {
        (void)BSP_UART_Clear(imu_comm.uart_instance);
    }

    return IMU_COMM_STATUS_OK;
}
