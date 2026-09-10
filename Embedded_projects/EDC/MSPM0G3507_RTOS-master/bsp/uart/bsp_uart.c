/**
 ******************************************************************************
 * @file    bsp_uart.c
 * @author  Xun Wei
 * @brief   UART RX DMA循环双缓冲实现
 * @note    FULL DMA通道把连续的ping与pong组成一个重复接收区域，每完成整个区域
 *          按ping、pong顺序调用实例注册的无参回调，全程不使用半传输中断。
 ******************************************************************************
 */

#include "bsp_uart.h"

#include <stddef.h>
#include <string.h>

#include "zf_common_interrupt.h"

static BSP_UARTInstance bsp_uart_instances[UART_NUM] = {0};                   /**< UART BSP 静态实例池，每个物理 UART 对应一个固定槽位 */
static BSP_UARTInstance* bsp_uart_dma_instances[DMA_SYS_N_DMA_CHANNEL] = {0}; /**< DMA通道到UART实例的静态映射 */

static UART_Regs* const bsp_uart_registers[UART_NUM] = {UART0, UART1, UART2, UART3}; /**< UART编号到硬件寄存器映射 */
static const IRQn_Type bsp_uart_irqs[UART_NUM] =
    {
        UART0_INT_IRQn,
        UART1_INT_IRQn,
        UART2_INT_IRQn,
        UART3_INT_IRQn}; /**< UART编号到CPU中断号映射 */
static const uint8_t bsp_uart_dma_triggers[UART_NUM] =
    {
        DMA_UART0_RX_TRIG,
        DMA_UART1_RX_TRIG,
        DMA_UART2_RX_TRIG,
        DMA_UART3_RX_TRIG}; /**< UART编号到RX DMA触发源映射 */

static const uint32_t bsp_uart_dma_interrupt_masks[DMA_SYS_N_DMA_CHANNEL] =
    {
        DL_DMA_INTERRUPT_CHANNEL0,
        DL_DMA_INTERRUPT_CHANNEL1,
        DL_DMA_INTERRUPT_CHANNEL2,
        DL_DMA_INTERRUPT_CHANNEL3,
        DL_DMA_INTERRUPT_CHANNEL4,
        DL_DMA_INTERRUPT_CHANNEL5,
        DL_DMA_INTERRUPT_CHANNEL6}; /**< DMA通道完整传输中断掩码映射 */

/**
 * @brief  获取FULL DMA通道Early-IRQ中断掩码
 * @param  dma_channel DMA通道编号
 * @retval 对应Early-IRQ掩码；非FULL通道返回0
 */
static uint32_t BSP_UART_Get_DMA_Early_Interrupt_Mask(uint8_t dma_channel)
{
    uint32_t interrupt_mask = 0U;

    switch (dma_channel)
    {
    case 0U:
        interrupt_mask = DL_DMA_FULL_CH_INTERRUPT_EARLY_CHANNEL0;
        break;
    case 1U:
        interrupt_mask = DL_DMA_FULL_CH_INTERRUPT_EARLY_CHANNEL1;
        break;
    case 2U:
        interrupt_mask = DL_DMA_FULL_CH_INTERRUPT_EARLY_CHANNEL2;
        break;
    default:
        break;
    }

    return interrupt_mask;
}

/**
 * @brief  判断DMA通道是否支持重复单次传输模式
 * @param  dma_channel DMA通道编号
 * @retval 1表示FULL通道并支持重复模式，0表示BASIC通道
 */
static uint8_t BSP_UART_DMA_Supports_Repeat(uint8_t dma_channel)
{
    return (BSP_UART_Get_DMA_Early_Interrupt_Mask(dma_channel) != 0U) ? 1U : 0U;
}

/**
 * @brief  获取 UART 引脚枚举中携带的 UART 编号
 * @param  pin_value UART TX 或 RX 引脚枚举值
 * @retval UART 编号
 */
static uint8_t BSP_UART_Get_Pin_UART_Index(uint32_t pin_value)
{
    return (uint8_t)((pin_value >> UART_INDEX_OFFSET) & UART_INDEX_MASK);
}

/**
 * @brief  判断 UART BSP 初始化配置是否合法
 * @param  config UART 初始化配置单
 * @retval 1 表示合法，0 表示非法
 */
static uint8_t BSP_UART_Is_Config_Valid(const BSP_UART_Init_Config_s* config)
{
    if ((config == NULL) || (config->uart_index >= UART_NUM) || (config->baudrate == 0U) || (config->dma_channel >= DMA_SYS_N_DMA_CHANNEL) || (config->rx_buffer_size == 0U) || (config->rx_buffer_size > BSP_UART_RX_BUFFER_SIZE))
    {
        return 0U;
    }

    if (BSP_UART_Get_Pin_UART_Index((uint32_t)config->tx_pin) != (uint8_t)config->uart_index)
    {
        return 0U;
    }

    if (BSP_UART_Get_Pin_UART_Index((uint32_t)config->rx_pin) != (uint8_t)config->uart_index)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief  配置并启动实例DMA接收区域
 * @param  instance UART BSP运行实例指针
 * @note   FULL通道使用连续的ping与pong作为一个重复传输区域；
 *         BASIC通道仍只启动active_buffer_index对应的单块缓冲区。
 */
static void BSP_UART_Start_DMA_Buffer(BSP_UARTInstance* instance)
{
    uint16_t transfer_size = instance->rx_buffer_size;
    uint8_t destination_buffer = instance->active_buffer_index;

    if (BSP_UART_DMA_Supports_Repeat(instance->dma_channel) != 0U)
    {
        destination_buffer = 0U;
        transfer_size = (uint16_t)(instance->rx_buffer_size * BSP_UART_RX_BUFFER_COUNT);
    }

    DL_DMA_setDestAddr(
        DMA,
        instance->dma_channel,
        (uint32_t)&instance->rx_buffer[destination_buffer][0]);
    DL_DMA_setTransferSize(DMA, instance->dma_channel, transfer_size);
    DL_DMA_enableChannel(DMA, instance->dma_channel);
}

/**
 * @brief  标记一块DMA缓冲区完成并执行上层回调
 * @param  instance 发生整块接收完成的UART BSP实例
 * @param  completed_buffer 已完成缓冲区编号，0为ping，1为pong
 * @note   回调执行期间completed_buffer_index保持指向当前通知的缓冲区。
 */
static void BSP_UART_Notify_Completed_Buffer(
    BSP_UARTInstance* instance,
    uint8_t completed_buffer)
{
    uint8_t next_buffer = (uint8_t)(completed_buffer ^ 1U);

    instance->completed_buffer_index = completed_buffer;
    instance->ready_buffer_mask |= (uint8_t)(1U << completed_buffer);

    /*
     * 下一块若仍标记为未消费，说明上层慢于DMA；它即将被覆盖，因此先撤销旧数据标记。
     * 正式回调链应在本次中断回调内完成解析或拷贝，避免持有缓冲区指针。
     */
    if ((instance->ready_buffer_mask & (uint8_t)(1U << next_buffer)) != 0U)
    {
        instance->ready_buffer_mask &= (uint8_t)~(1U << next_buffer);
        if (instance->read_buffer_index == next_buffer)
        {
            instance->read_offset = 0U;
        }
    }

    if (instance->callback != NULL)
    {
        instance->callback();
    }
}

/**
 * @brief  处理一次UART RX DMA完整接收区域完成事件
 * @param  instance 发生接收区域完成的UART BSP实例
 * @note   FULL通道的一次DMA区域包含ping与pong两块，完整中断中按顺序通知两次；
 *         不使用半传输中断。BASIC通道仍按单块完成后软件重装。
 */
static void BSP_UART_Handle_DMA_Complete(BSP_UARTInstance* instance)
{
    if (BSP_UART_DMA_Supports_Repeat(instance->dma_channel) != 0U)
    {
        instance->active_buffer_index = 0U;
        BSP_UART_Notify_Completed_Buffer(instance, 0U);
        BSP_UART_Notify_Completed_Buffer(instance, 1U);
    } else
    {
        uint8_t completed_buffer = instance->active_buffer_index;

        instance->active_buffer_index ^= 1U;
        BSP_UART_Start_DMA_Buffer(instance);
        BSP_UART_Notify_Completed_Buffer(instance, completed_buffer);
    }
}

/**
 * @brief  注册一个 UART BSP 实例
 * @param  config UART 初始化配置单
 * @retval 成功时返回实例指针，参数非法或指定 UART 已注册时返回空指针
 */
BSP_UARTInstance* BSP_UART_Register(const BSP_UART_Init_Config_s* config)
{
    BSP_UARTInstance* instance = NULL;

    if (BSP_UART_Is_Config_Valid(config) == 0U)
    {
        return NULL;
    }

    instance = &bsp_uart_instances[config->uart_index];
    if ((instance->is_registered != 0U) || (bsp_uart_dma_instances[config->dma_channel] != NULL))
    {
        return NULL;
    }

    memset(instance, 0, sizeof(*instance));
    instance->uart_index = config->uart_index;
    instance->dma_channel = config->dma_channel;
    instance->rx_buffer_size = config->rx_buffer_size;
    instance->rx_buffer[0] = &instance->rx_storage[0];
    instance->rx_buffer[1] = &instance->rx_storage[config->rx_buffer_size];
    instance->callback = config->callback;
    instance->is_registered = 1U;
    bsp_uart_dma_instances[instance->dma_channel] = instance;

    uart_init(config->uart_index, config->baudrate, config->tx_pin, config->rx_pin);

    /*
     * 逐飞UART初始化结束时外设已经使能。FIFO和DMA事件属于配置项，
     * 因此先停用UART，完成配置后再恢复，避免运行中修改CTL0。
     */
    DL_UART_Main_disable(bsp_uart_registers[instance->uart_index]);
    DL_UART_Main_enableFIFOs(bsp_uart_registers[instance->uart_index]);
    DL_UART_Main_setRXFIFOThreshold(bsp_uart_registers[instance->uart_index], DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_enableDMAReceiveEvent(bsp_uart_registers[instance->uart_index], DL_UART_DMA_INTERRUPT_RX);
    DL_UART_Main_clearInterruptStatus(bsp_uart_registers[instance->uart_index], DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);
    DL_UART_Main_enableInterrupt(bsp_uart_registers[instance->uart_index], DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);
    DL_UART_Main_enable(bsp_uart_registers[instance->uart_index]);

    {
        uint32_t early_interrupt_mask = BSP_UART_Get_DMA_Early_Interrupt_Mask(instance->dma_channel);
        const DL_DMA_Config dma_config =
            {
                .transferMode = (early_interrupt_mask != 0U) ? DL_DMA_FULL_CH_REPEAT_SINGLE_TRANSFER_MODE : DL_DMA_SINGLE_TRANSFER_MODE,
                .extendedMode = DL_DMA_NORMAL_MODE,
                .destIncrement = DL_DMA_ADDR_INCREMENT,
                .srcIncrement = DL_DMA_ADDR_UNCHANGED,
                .destWidth = DL_DMA_WIDTH_BYTE,
                .srcWidth = DL_DMA_WIDTH_BYTE,
                .trigger = bsp_uart_dma_triggers[instance->uart_index],
                .triggerType = DL_DMA_TRIGGER_TYPE_EXTERNAL};

        DL_DMA_disableChannel(DMA, instance->dma_channel);
        DL_DMA_initChannel(DMA, instance->dma_channel, &dma_config);
        DL_DMA_setSrcAddr(DMA, instance->dma_channel, (uint32_t)&bsp_uart_registers[instance->uart_index]->RXDATA);

        /*
         * HALF阈值属于FULL通道Early-IRQ。本BSP只使用整块完成中断，
         * 初始化时显式关闭阈值、屏蔽并清除Early-IRQ。
         */
        if (early_interrupt_mask != 0U)
        {
            DL_DMA_Full_Ch_setEarlyInterruptThreshold(DMA, instance->dma_channel, DL_DMA_EARLY_INTERRUPT_THRESHOLD_DISABLED);
            DL_DMA_disableInterrupt(DMA, early_interrupt_mask);
            DL_DMA_clearInterruptStatus(DMA, early_interrupt_mask);
        }

        DL_DMA_clearInterruptStatus(DMA, bsp_uart_dma_interrupt_masks[instance->dma_channel]);
        DL_DMA_disableInterrupt(DMA, bsp_uart_dma_interrupt_masks[instance->dma_channel]);
    }

    BSP_UART_Start_DMA_Buffer(instance);
    interrupt_enable(bsp_uart_irqs[instance->uart_index]);

    return instance;
}

/**
 * @brief  处理指定 UART 的 RX DMA 整块完成中断
 * @param  uart_index 发生 RX DMA 整块完成事件的 UART 外设编号
 * @note   仅处理已经注册到静态实例池的 UART；半传输 Early IRQ 不参与本流程。
 */
void BSP_UART_DMA_RX_IRQHandler(uart_index_enum uart_index)
{
    BSP_UARTInstance* instance = NULL;

    if (uart_index >= UART_NUM)
    {
        return;
    }

    instance = &bsp_uart_instances[uart_index];
    if (instance->is_registered == 0U)
    {
        return;
    }

    /*
     * DMA通道完成中断虽未使能，仍清除其原始完成状态；随后撤销UART锁存的
     * DMA_DONE_RX，再重装DMA，避免旧状态残留到下一块缓冲区。
     */
    DL_DMA_clearInterruptStatus(DMA, bsp_uart_dma_interrupt_masks[instance->dma_channel]);
    DL_UART_Main_clearInterruptStatus(bsp_uart_registers[uart_index], DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);
    BSP_UART_Handle_DMA_Complete(instance);
}

/**
 * @brief  从 UART BSP 接收缓冲区读取一个原始字节
 * @param  instance UART BSP 运行实例指针
 * @param  data 原始字节输出指针
 * @retval BSP_UART_STATUS_OK 表示成功，BSP_UART_STATUS_EMPTY 表示暂无数据，其他值表示错误
 * @note   兼容接口：用于尚未迁移到整块回调的module读取已经完成的DMA块。
 */
uint8_t BSP_UART_Read_Byte(BSP_UARTInstance* instance, uint8_t* data)
{
    uint32 primask = 0U;
    uint8_t read_buffer_mask = 0U;

    if ((instance == NULL) || (data == NULL))
    {
        return BSP_UART_STATUS_NULL;
    }

    if (instance->is_registered == 0U)
    {
        return BSP_UART_STATUS_INVALID;
    }

    primask = interrupt_global_disable();

    read_buffer_mask = (uint8_t)(1U << instance->read_buffer_index);
    if ((instance->ready_buffer_mask & read_buffer_mask) == 0U)
    {
        instance->read_buffer_index ^= 1U;
        instance->read_offset = 0U;
        read_buffer_mask = (uint8_t)(1U << instance->read_buffer_index);
        if ((instance->ready_buffer_mask & read_buffer_mask) == 0U)
        {
            interrupt_global_enable(primask);
            return BSP_UART_STATUS_EMPTY;
        }
    }

    *data = instance->rx_buffer[instance->read_buffer_index][instance->read_offset];
    instance->read_offset++;
    if (instance->read_offset >= instance->rx_buffer_size)
    {
        instance->ready_buffer_mask &= (uint8_t)~read_buffer_mask;
        instance->read_offset = 0U;
        instance->read_buffer_index ^= 1U;
    }

    interrupt_global_enable(primask);

    return BSP_UART_STATUS_OK;
}

/**
 * @brief  通过 UART BSP 发送一段数据
 * @param  instance UART BSP 运行实例指针
 * @param  data 待发送数据指针
 * @param  len 待发送数据长度，单位 byte
 * @retval BSP_UART_STATUS_OK 表示成功，其他值表示错误
 */
uint8_t BSP_UART_Write_Buffer(BSP_UARTInstance* instance, const uint8_t* data, uint16_t len)
{
    if ((instance == NULL) || ((data == NULL) && (len != 0U)))
    {
        return BSP_UART_STATUS_NULL;
    }

    if (instance->is_registered == 0U)
    {
        return BSP_UART_STATUS_INVALID;
    }

    if (len != 0U)
    {
        uart_write_buffer(instance->uart_index, data, len);
    }

    return BSP_UART_STATUS_OK;
}

/**
 * @brief  清空UART BSP DMA接收缓冲区并从ping重新开始
 * @param  instance UART BSP 运行实例指针
 * @retval BSP_UART_STATUS_OK 表示成功，其他值表示错误
 * @note   会短暂关闭全局中断，清除DMA与UART完成状态并重新启动接收。
 */
uint8_t BSP_UART_Clear(BSP_UARTInstance* instance)
{
    uint32 primask = 0U;

    if (instance == NULL)
    {
        return BSP_UART_STATUS_NULL;
    }

    if (instance->is_registered == 0U)
    {
        return BSP_UART_STATUS_INVALID;
    }

    primask = interrupt_global_disable();

    DL_DMA_disableChannel(DMA, instance->dma_channel);
    DL_DMA_clearInterruptStatus(DMA, bsp_uart_dma_interrupt_masks[instance->dma_channel]);
    DL_UART_Main_clearInterruptStatus(bsp_uart_registers[instance->uart_index], DL_UART_MAIN_INTERRUPT_DMA_DONE_RX);

    instance->active_buffer_index = 0U;
    instance->completed_buffer_index = 0U;
    instance->ready_buffer_mask = 0U;
    instance->read_buffer_index = 0U;
    instance->read_offset = 0U;
    memset((void*)instance->rx_storage, 0, sizeof(instance->rx_storage));
    BSP_UART_Start_DMA_Buffer(instance);

    interrupt_global_enable(primask);

    return BSP_UART_STATUS_OK;
}
