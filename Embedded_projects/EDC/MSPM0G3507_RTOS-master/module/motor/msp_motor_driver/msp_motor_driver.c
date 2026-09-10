/**
 ******************************************************************************
 * @file    msp_motor_driver.c
 * @author  Xun Wei
 * @brief   MSP串口电机驱动板收发实现
 * @note    本文件属于module层；接收解析运行在UART DMA完成中断回调中，
 *          不依赖DMA分块与21字节协议帧对齐。
 ******************************************************************************
 */

#include "msp_motor_driver.h"

#include <stddef.h>
#include <string.h>

#include "bsp_rtos.h"
#include "crc16.h"

#define MSP_MOTOR_DRIVER_ADDRESS 0x0AU                 /**< 驱动板固定Modbus从站地址 */
#define MSP_MOTOR_DRIVER_READ_FUNCTION 0x03U           /**< 主动反馈使用的读寄存器功能码 */
#define MSP_MOTOR_DRIVER_WRITE_SINGLE_FUNCTION 0x06U   /**< 写单个保持寄存器功能码 */
#define MSP_MOTOR_DRIVER_WRITE_MULTIPLE_FUNCTION 0x10U /**< 写多个保持寄存器功能码 */
#define MSP_MOTOR_DRIVER_FEEDBACK_BYTE_COUNT 0x10U     /**< 主动反馈携带的数据长度，单位byte */
#define MSP_MOTOR_DRIVER_FEEDBACK_CRC_DATA_SIZE 19U    /**< 21字节反馈中参与CRC计算的前导长度 */
#define MSP_MOTOR_DRIVER_CLOSED_LOOP_FRAME_SIZE 8U     /**< 进入闭环指令长度，单位byte */
#define MSP_MOTOR_DRIVER_SPEED_FRAME_SIZE 17U          /**< 四电机速度指令长度，单位byte */
#define MSP_MOTOR_DRIVER_CLOSED_LOOP_CRC_SIZE 6U       /**< 进入闭环指令参与CRC计算的前导长度 */
#define MSP_MOTOR_DRIVER_SPEED_CRC_SIZE 15U            /**< 四电机速度指令参与CRC计算的前导长度 */

/**
 * @brief 一次有效反馈的内部一致快照
 */
typedef struct
{
    MSPMotorDriver_Feedback_s feedback; /**< 已解析的正式反馈 */
} MSPMotorDriver_Feedback_Snapshot_s;

/**
 * @brief MSP串口电机驱动板唯一运行实例
 */
struct MSPMotorDriverInstance
{
    BSP_UARTInstance* uart_instance;                               /**< UART BSP实例，所有权归BSP静态实例池 */
    MSPMotorDriver_Feedback_Snapshot_s feedback_snapshot[2];       /**< 中断发布和任务读取使用的双快照 */
    MSPMotorDriver_Receive_Statistics_s receive_statistics;        /**< 接收、CRC和同步诊断统计 */
    uint8_t candidate_frame[MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE]; /**< 跨DMA块保存的当前21字节候选帧 */
    uint8_t candidate_length;                                      /**< 当前候选帧已有字节数，范围0..21 */
    volatile uint8_t active_snapshot_index;                        /**< 最近有效反馈快照编号，0或1 */
    uint32_t feedback_sequence;                                    /**< 下一个有效反馈序号的内部计数 */
    uint8_t is_registered;                                         /**< 1表示module及UART均已注册，0表示未注册 */
};

static MSPMotorDriverInstance msp_motor_driver_instance = {0};            /**< 唯一私有静态实例 */
static MSPMotorDriverInstance* msp_motor_driver_callback_instance = NULL; /**< DMA无参数回调使用的唯一实例上下文，不拥有对象 */

/**
 * @brief  检查公开方法收到的实例是否为已注册的唯一对象
 * @param  instance 驱动板运行实例指针，允许为空
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示实例可用，其他值表示空指针、非法对象或尚未注册
 */
static uint8_t MSPMotorDriver_Check_Instance(MSPMotorDriverInstance* instance)
{
    if (instance == NULL)
    {
        return MSP_MOTOR_DRIVER_STATUS_NULL;
    }

    if (instance != &msp_motor_driver_instance)
    {
        return MSP_MOTOR_DRIVER_STATUS_INVALID;
    }

    if ((instance->is_registered == 0U) || (instance->uart_instance == NULL))
    {
        return MSP_MOTOR_DRIVER_STATUS_NOT_INIT;
    }

    return MSP_MOTOR_DRIVER_STATUS_OK;
}

/**
 * @brief  通过已注册UART BSP阻塞发送一帧协议数据
 * @param  instance 已通过内部检查的驱动板运行实例指针
 * @param  frame 待发送帧，只在调用期间读取
 * @param  frame_size 帧长度，单位byte
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示发送调用成功，TRANSMIT_FAILED表示UART BSP返回错误
 */
static uint8_t MSPMotorDriver_Write_Frame(MSPMotorDriverInstance* instance, const uint8_t* frame, uint16_t frame_size)
{
    uint8_t uart_status = BSP_UART_Write_Buffer(instance->uart_instance, frame, frame_size);

    return (uart_status == BSP_UART_STATUS_OK) ? MSP_MOTOR_DRIVER_STATUS_OK : MSP_MOTOR_DRIVER_STATUS_TRANSMIT_FAILED;
}

/**
 * @brief  从协议帧读取一个大端有符号16位字段
 * @param  data 字段高字节起始地址，不允许为空
 * @retval 解析后的int16_t协议原始值
 */
static int16_t MSPMotorDriver_Read_BE_I16(const uint8_t* data)
{
    uint16_t raw_value = (uint16_t)(((uint16_t)data[0] << 8U) | (uint16_t)data[1]);

    return (int16_t)raw_value;
}

/**
 * @brief  在CRC失败后保留候选帧末尾可能存在的新包头前缀
 * @param  instance 驱动板运行实例指针，不允许为空
 * @note   候选帧可能包含下一帧的完整包头或包头前1/2字节，保留该后缀可避免跨候选丢同步。
 */
static void MSPMotorDriver_Resynchronize_Candidate(MSPMotorDriverInstance* instance)
{
    uint8_t keep_index = MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE;
    uint8_t index = 1U;

    for (index = 1U;
         index < MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE;
         index++)
    {
        uint8_t remaining =
            (uint8_t)(MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE - index);

        if (instance->candidate_frame[index] != MSP_MOTOR_DRIVER_ADDRESS)
        {
            continue;
        }

        if (remaining == 1U)
        {
            keep_index = index;
            break;
        }

        if (instance->candidate_frame[(uint8_t)(index + 1U)] != MSP_MOTOR_DRIVER_READ_FUNCTION)
        {
            continue;
        }

        if (remaining == 2U)
        {
            keep_index = index;
            break;
        }

        if (instance->candidate_frame[(uint8_t)(index + 2U)] == MSP_MOTOR_DRIVER_FEEDBACK_BYTE_COUNT)
        {
            keep_index = index;
            break;
        }
    }

    if (keep_index < MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE)
    {
        uint8_t retained_length = (uint8_t)(MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE - keep_index);

        instance->receive_statistics.discarded_byte_count += keep_index;
        memmove(instance->candidate_frame, &instance->candidate_frame[keep_index], retained_length);
        instance->candidate_length = retained_length;
    } else
    {
        instance->receive_statistics.discarded_byte_count += MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE;
        instance->candidate_length = 0U;
    }
}

/**
 * @brief  发布一个CRC正确的21字节反馈帧
 * @param  instance 驱动板运行实例指针，不允许为空
 * @note   中断只写非活动快照，全部字段完成后再切换活动编号，任务侧通过临界区复制。
 */
static void MSPMotorDriver_Publish_Feedback(MSPMotorDriverInstance* instance)
{
    uint8_t target_snapshot =
        (uint8_t)(instance->active_snapshot_index ^ 1U);
    MSPMotorDriver_Feedback_Snapshot_s* snapshot =
        &instance->feedback_snapshot[target_snapshot];
    uint8_t motor_index = 0U;

    for (motor_index = 0U; motor_index < MSP_MOTOR_DRIVER_MOTOR_COUNT; motor_index++)
    {
        snapshot->feedback.encoder_count[motor_index] = MSPMotorDriver_Read_BE_I16(&instance->candidate_frame[(uint8_t)(3U + motor_index * 2U)]);
        snapshot->feedback.speed[motor_index] = MSPMotorDriver_Read_BE_I16(&instance->candidate_frame[(uint8_t)(11U + motor_index * 2U)]);
    }

    instance->feedback_sequence++;
    snapshot->feedback.sequence = instance->feedback_sequence;
    instance->receive_statistics.valid_frame_count++;
    instance->receive_statistics.is_synchronized = 1U;
    instance->active_snapshot_index = target_snapshot;
}

/**
 * @brief  校验并处理一个完整21字节候选帧
 * @param  instance 驱动板运行实例指针，不允许为空
 */
static void MSPMotorDriver_Process_Complete_Candidate(MSPMotorDriverInstance* instance)
{
    uint16_t calculated_crc = CRC16_Modbus_Calculate(instance->candidate_frame, MSP_MOTOR_DRIVER_FEEDBACK_CRC_DATA_SIZE);
    uint16_t received_crc = (uint16_t)((uint16_t)instance->candidate_frame[19] | ((uint16_t)instance->candidate_frame[20] << 8U));

    instance->receive_statistics.last_calculated_crc = calculated_crc;
    instance->receive_statistics.last_received_crc = received_crc;

    if (calculated_crc == received_crc)
    {
        MSPMotorDriver_Publish_Feedback(instance);
        instance->candidate_length = 0U;
        return;
    }

    if (instance->receive_statistics.is_synchronized != 0U)
    {
        instance->receive_statistics.crc_error_count++;
        instance->receive_statistics.sync_loss_count++;
        instance->receive_statistics.is_synchronized = 0U;
    } else
    {
        instance->receive_statistics.search_crc_reject_count++;
    }

    MSPMotorDriver_Resynchronize_Candidate(instance);
}

/**
 * @brief  消费DMA字节流中的一个原始字节
 * @param  instance 驱动板运行实例指针，不允许为空
 * @param  data 当前原始字节
 * @note   前三个字节单独执行包头筛选，后18字节可包含任意数值；候选满21字节后执行CRC校验。
 */
static void MSPMotorDriver_Process_Byte(MSPMotorDriverInstance* instance, uint8_t data)
{
    if (instance->candidate_length == 0U)
    {
        if (data == MSP_MOTOR_DRIVER_ADDRESS)
        {
            instance->candidate_frame[0] = data;
            instance->candidate_length = 1U;
        } else
        {
            instance->receive_statistics.discarded_byte_count++;
        }
        return;
    }

    if (instance->candidate_length == 1U)
    {
        if (data == MSP_MOTOR_DRIVER_READ_FUNCTION)
        {
            instance->candidate_frame[1] = data;
            instance->candidate_length = 2U;
        } else if (data == MSP_MOTOR_DRIVER_ADDRESS)
        {
            instance->receive_statistics.discarded_byte_count++;
            instance->candidate_frame[0] = data;
        } else
        {
            instance->receive_statistics.discarded_byte_count += 2U;
            instance->candidate_length = 0U;
        }
        return;
    }

    if (instance->candidate_length == 2U)
    {
        if (data == MSP_MOTOR_DRIVER_FEEDBACK_BYTE_COUNT)
        {
            instance->candidate_frame[2] = data;
            instance->candidate_length = 3U;
        } else if (data == MSP_MOTOR_DRIVER_ADDRESS)
        {
            instance->receive_statistics.discarded_byte_count += 2U;
            instance->candidate_frame[0] = data;
            instance->candidate_length = 1U;
        } else
        {
            instance->receive_statistics.discarded_byte_count += 3U;
            instance->candidate_length = 0U;
        }
        return;
    }

    instance->candidate_frame[instance->candidate_length] = data;
    instance->candidate_length++;

    if (instance->candidate_length >= MSP_MOTOR_DRIVER_FEEDBACK_FRAME_SIZE)
    {
        MSPMotorDriver_Process_Complete_Candidate(instance);
    }
}

/**
 * @brief  消费最近完成的UART DMA接收块
 * @note   本函数运行在UART中断上下文；只进行固定长度字节流解析，不发送、不阻塞、不调用RTOS。
 */
static void MSPMotorDriver_UART_RX_Callback(void)
{
    MSPMotorDriverInstance* instance =
        msp_motor_driver_callback_instance;
    uint8_t completed_buffer = 0U;
    uint16_t byte_index = 0U;

    if ((instance == NULL) || (instance->is_registered == 0U) || (instance->uart_instance == NULL))
    {
        return;
    }

    completed_buffer = instance->uart_instance->completed_buffer_index;
    instance->receive_statistics.dma_callback_count++;

    for (byte_index = 0U;
         byte_index < instance->uart_instance->rx_buffer_size;
         byte_index++)
    {
        MSPMotorDriver_Process_Byte(instance, instance->uart_instance->rx_buffer[completed_buffer][byte_index]);
    }
}

/**
 * @brief  注册唯一MSP串口电机驱动板实例
 * @param  config module初始化配置单，只在调用期间读取
 * @retval 成功时返回静态实例指针；参数非法、重复注册或UART BSP注册失败时返回空指针
 */
MSPMotorDriverInstance* MSPMotorDriver_Register(const MSPMotorDriver_Init_Config_s* config)
{
    BSP_UART_Init_Config_s uart_config = {0};

    if ((config == NULL) || (config->uart_config.callback != NULL))
    {
        return NULL;
    }

    if (msp_motor_driver_instance.is_registered != 0U)
    {
        return NULL;
    }

    memset(&msp_motor_driver_instance, 0, sizeof(msp_motor_driver_instance));
    uart_config = config->uart_config;
    uart_config.callback = MSPMotorDriver_UART_RX_Callback;
    msp_motor_driver_callback_instance = &msp_motor_driver_instance;

    msp_motor_driver_instance.uart_instance =
        BSP_UART_Register(&uart_config);
    if (msp_motor_driver_instance.uart_instance == NULL)
    {
        msp_motor_driver_callback_instance = NULL;
        memset(&msp_motor_driver_instance, 0, sizeof(msp_motor_driver_instance));
        return NULL;
    }

    msp_motor_driver_instance.is_registered = 1U;

    return &msp_motor_driver_instance;
}

/**
 * @brief  发送驱动板进入闭环指令
 * @param  instance 驱动板运行实例指针
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示发送调用成功，其他值表示实例或UART发送错误
 * @note   固定写保持寄存器0x0008为0x0001，CRC按低字节、高字节顺序发送；
 *         本函数阻塞且只允许在任务上下文调用。
 */
uint8_t MSPMotorDriver_Enter_Closed_Loop(MSPMotorDriverInstance* instance)
{
    uint8_t frame[MSP_MOTOR_DRIVER_CLOSED_LOOP_FRAME_SIZE] =
        {
            MSP_MOTOR_DRIVER_ADDRESS,
            MSP_MOTOR_DRIVER_WRITE_SINGLE_FUNCTION,
            0x00U,
            0x08U,
            0x00U,
            0x01U,
            0x00U,
            0x00U};
    uint16_t crc = 0U;
    uint8_t status = MSPMotorDriver_Check_Instance(instance);

    if (status != MSP_MOTOR_DRIVER_STATUS_OK)
    {
        return status;
    }

    crc = CRC16_Modbus_Calculate(
        frame,
        MSP_MOTOR_DRIVER_CLOSED_LOOP_CRC_SIZE);
    frame[6] = (uint8_t)(crc & 0x00FFU);
    frame[7] = (uint8_t)((crc >> 8U) & 0x00FFU);

    return MSPMotorDriver_Write_Frame(instance, frame, MSP_MOTOR_DRIVER_CLOSED_LOOP_FRAME_SIZE);
}

/**
 * @brief  同时设置四个电机的速度
 * @param  instance 驱动板运行实例指针
 * @param  speed 电机1..4速度协议原始值数组，有效范围-50..50，只在调用期间读取
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示发送调用成功，其他值表示参数、实例或UART发送错误
 * @note   四个int16_t按电机1..4顺序和大端字节序写入0x0000起始的四个保持寄存器；
 *         本函数不执行限幅，调用者必须保证每路速度处于-50..50；
 *         本函数阻塞且只允许在任务上下文调用。
 */
uint8_t MSPMotorDriver_Set_Four_Speeds(MSPMotorDriverInstance* instance, const int16_t speed[MSP_MOTOR_DRIVER_MOTOR_COUNT])
{
    uint8_t frame[MSP_MOTOR_DRIVER_SPEED_FRAME_SIZE] =
        {
            MSP_MOTOR_DRIVER_ADDRESS,
            MSP_MOTOR_DRIVER_WRITE_MULTIPLE_FUNCTION,
            0x00U,
            0x00U,
            0x00U,
            0x04U,
            0x08U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U};
    uint16_t crc = 0U;
    uint8_t motor_index = 0U;
    uint8_t status = 0U;

    if ((instance == NULL) || (speed == NULL))
    {
        return MSP_MOTOR_DRIVER_STATUS_NULL;
    }

    status = MSPMotorDriver_Check_Instance(instance);
    if (status != MSP_MOTOR_DRIVER_STATUS_OK)
    {
        return status;
    }

    for (motor_index = 0U; motor_index < MSP_MOTOR_DRIVER_MOTOR_COUNT; motor_index++)
    {
        uint16_t raw_speed = (uint16_t)speed[motor_index];
        uint8_t frame_offset = (uint8_t)(7U + motor_index * 2U);

        frame[frame_offset] = (uint8_t)((raw_speed >> 8U) & 0x00FFU);
        frame[(uint8_t)(frame_offset + 1U)] = (uint8_t)(raw_speed & 0x00FFU);
    }

    crc = CRC16_Modbus_Calculate(frame, MSP_MOTOR_DRIVER_SPEED_CRC_SIZE);
    frame[15] = (uint8_t)(crc & 0x00FFU);
    frame[16] = (uint8_t)((crc >> 8U) & 0x00FFU);

    return MSPMotorDriver_Write_Frame(instance, frame, MSP_MOTOR_DRIVER_SPEED_FRAME_SIZE);
}

/**
 * @brief  读取最近一次CRC正确的驱动板反馈
 * @param  instance 驱动板运行实例指针
 * @param  feedback 反馈输出指针，由调用者持有存储
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示成功，NO_FEEDBACK表示尚无有效帧，其他值表示参数或实例错误
 */
uint8_t MSPMotorDriver_Get_Latest_Feedback(MSPMotorDriverInstance* instance, MSPMotorDriver_Feedback_s* feedback)
{
    uint32_t interrupt_state = 0U;

    if ((instance == NULL) || (feedback == NULL))
    {
        return MSP_MOTOR_DRIVER_STATUS_NULL;
    }

    if (instance != &msp_motor_driver_instance)
    {
        return MSP_MOTOR_DRIVER_STATUS_INVALID;
    }

    if (instance->is_registered == 0U)
    {
        return MSP_MOTOR_DRIVER_STATUS_NOT_INIT;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (instance->receive_statistics.valid_frame_count == 0U)
    {
        BSP_RTOS_Exit_Critical(interrupt_state);
        return MSP_MOTOR_DRIVER_STATUS_NO_FEEDBACK;
    }

    *feedback = instance->feedback_snapshot[instance->active_snapshot_index].feedback;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return MSP_MOTOR_DRIVER_STATUS_OK;
}

/**
 * @brief  读取驱动板接收诊断统计
 * @param  instance 驱动板运行实例指针
 * @param  statistics 统计输出指针，由调用者持有存储
 * @retval MSP_MOTOR_DRIVER_STATUS_OK表示成功，其他值表示参数或实例错误
 */
uint8_t MSPMotorDriver_Get_Receive_Statistics(MSPMotorDriverInstance* instance, MSPMotorDriver_Receive_Statistics_s* statistics)
{
    uint32_t interrupt_state = 0U;

    if ((instance == NULL) || (statistics == NULL))
    {
        return MSP_MOTOR_DRIVER_STATUS_NULL;
    }

    if (instance != &msp_motor_driver_instance)
    {
        return MSP_MOTOR_DRIVER_STATUS_INVALID;
    }

    if (instance->is_registered == 0U)
    {
        return MSP_MOTOR_DRIVER_STATUS_NOT_INIT;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    *statistics = instance->receive_statistics;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return MSP_MOTOR_DRIVER_STATUS_OK;
}
