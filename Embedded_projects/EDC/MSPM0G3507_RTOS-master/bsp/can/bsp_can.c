/**
 ******************************************************************************
 * @file    bsp_can.c
 * @author  Xun Wei
 * @brief   CAN板级通信实现
 * @note    当前阶段封装MSPM0G3507 CANFD0，固定使用PA26 CANTX与PA27 CANRX，
 *          实现1 Mbps经典CAN正常模式、29位扩展帧发送和RX FIFO0中断接收。
 ******************************************************************************
 */

#include "bsp_can.h"

#include <stddef.h>
#include <string.h>

#include "ti_msp_dl_config.h"
#include "bsp_rtos.h"

#define CAN_INSTANCE_CNT 2U              /**< CAN静态接收实例池容量上限 */
#define CAN_POWER_STARTUP_DELAY_MS 1U    /**< MCAN电源域稳定等待时间，单位ms */
#define CAN_HARDWARE_WAIT_COUNT 100000U  /**< 等待MCAN硬件状态的轮询上限 */
#define CAN_MEMORY_INIT_TIMEOUT_MS 100U  /**< 等待MCAN消息RAM初始化完成的最大时间，单位ms */
#define CAN_TX_BUFFER_WAIT_COUNT 100000U /**< 等待专用TX Buffer 0空闲的轮询上限 */
#define CAN_EXT_ID_MAX 0x1FFFFFFFU       /**< 29位扩展ID最大值 */
#define CAN_TX_BUFFER_INDEX 0U           /**< 当前阶段使用的专用发送缓冲区编号 */
#define CAN_TX_BUFFER_START_ADDR 0U      /**< 消息RAM专用TX Buffer起始字节地址 */
#define CAN_RX_FIFO0_START_ADDR 16U      /**< 消息RAM RX FIFO0起始字节地址 */
#define CAN_RX_FIFO0_ELEMENT_COUNT 2U    /**< RX FIFO0元素数量 */
#define CAN_RX_BUFFER_START_ADDR 80U     /**< 未使用RX Buffer的保留起始字节地址 */
#define CAN_INTERRUPT_MASK (DL_MCAN_INTERRUPT_RF0N | DL_MCAN_INTERRUPT_RF0L | DL_MCAN_INTERRUPT_BO | DL_MCAN_INTERRUPT_EP | DL_MCAN_INTERRUPT_EW | DL_MCAN_INTERRUPT_PEA | DL_MCAN_INTERRUPT_PED | DL_MCAN_INTERRUPT_TC)

static uint8_t can_instance_count = 0U;                   /**< 当前已注册CAN实例数量 */
static CANInstance can_instances[CAN_INSTANCE_CNT] = {0}; /**< CAN静态实例池 */
static uint8_t can_hardware_initialized = 0U;             /**< 非0表示CANFD0已经初始化 */
static CAN_Diagnostics_s can_diagnostics = {0};           /**< CAN控制器诊断缓存 */
static uint16_t can_last_rx_timestamp = 0U;               /**< 最近一次16位MCAN接收时间戳 */
static uint64_t can_rx_timestamp_epoch = 0U;              /**< 16位MCAN时间戳回绕扩展量 */

static const DL_MCAN_ClockConfig can_clock_config = {
    .clockSel = DL_MCAN_FCLK_HFCLK,
    .divider = DL_MCAN_FCLK_DIV_1,
};

static const DL_MCAN_InitParams can_init_params = {
    .fdMode = false,
    .brsEnable = false,
    .txpEnable = false,
    .efbi = false,
    .pxhddisable = false,
    .darEnable = false,
    .wkupReqEnable = false,
    .autoWkupEnable = false,
    .emulationEnable = true,
    .wdcPreload = 255U,
    .tdcConfig = {.tdcf = 0U, .tdco = 0U},
    .tdcEnable = false,
};

static const DL_MCAN_ConfigParams can_config_params = {
    .monEnable = false,
    .asmEnable = false,
    .tsPrescalar = 0U,
    .tsSelect = 1U,
    .timeoutSelect = DL_MCAN_TIMEOUT_SELECT_CONT,
    .timeoutPreload = 0U,
    .timeoutCntEnable = false,
    .filterConfig = {
        .rrfe = true,
        .rrfs = true,
        .anfe = 0U,
        .anfs = 3U,
    },
};

/*
 * CANCLK来自40 MHz HFCLK。寄存器字段均按“实际值减1”编码：
 * 1 Mbps = 40 MHz / (1 * 40 TQ)，采样点为(1 + 34) / 40 = 87.5%。
 */
static const DL_MCAN_BitTimingParams can_bit_timing_1mbps = {
    .nomRatePrescalar = 0U,
    .nomTimeSeg1 = 33U,
    .nomTimeSeg2 = 4U,
    .nomSynchJumpWidth = 4U,
    .dataRatePrescalar = 0U,
    .dataTimeSeg1 = 0U,
    .dataTimeSeg2 = 0U,
    .dataSynchJumpWidth = 0U,
};

static const DL_MCAN_MsgRAMConfigParams can_msg_ram_config = {
    .flssa = 0U,
    .lss = 0U,
    .flesa = 0U,
    .lse = 0U,
    .txStartAddr = CAN_TX_BUFFER_START_ADDR,
    .txBufNum = 1U,
    .txFIFOSize = 0U,
    .txBufMode = 0U,
    .txBufElemSize = DL_MCAN_ELEM_SIZE_8BYTES,
    .txEventFIFOStartAddr = 0U,
    .txEventFIFOSize = 0U,
    .txEventFIFOWaterMark = 0U,
    .rxFIFO0startAddr = CAN_RX_FIFO0_START_ADDR,
    .rxFIFO0size = CAN_RX_FIFO0_ELEMENT_COUNT,
    .rxFIFO0waterMark = 0U,
    .rxFIFO0OpMode = 0U,
    .rxFIFO1startAddr = 0U,
    .rxFIFO1size = 0U,
    .rxFIFO1waterMark = 0U,
    .rxFIFO1OpMode = 0U,
    .rxBufStartAddr = CAN_RX_BUFFER_START_ADDR,
    .rxBufElemSize = DL_MCAN_ELEM_SIZE_8BYTES,
    .rxFIFO0ElemSize = DL_MCAN_ELEM_SIZE_8BYTES,
    .rxFIFO1ElemSize = DL_MCAN_ELEM_SIZE_8BYTES,
};

/**
 * @brief 在有限轮询次数内等待MCAN进入指定工作模式
 * @param mode 目标工作模式，取值为DL_MCAN_OPERATION_MODE
 * @retval CAN_STATUS_OK表示进入目标模式，CAN_STATUS_TIMEOUT表示等待超时
 */
static CAN_Status_e CAN_Wait_Operation_Mode(uint32_t mode)
{
    uint32_t wait_count = CAN_HARDWARE_WAIT_COUNT;

    while ((DL_MCAN_getOpMode(CANFD0) != mode) && (wait_count > 0U))
    {
        wait_count--;
    }

    return (wait_count > 0U) ? CAN_STATUS_OK : CAN_STATUS_TIMEOUT;
}

/**
 * @brief  等待MCAN消息RAM初始化完成
 * @retval CAN_STATUS_OK 表示初始化完成
 * @retval CAN_STATUS_TIMEOUT 表示100 ms内未完成初始化
 * @note   调度器启动前由BSP_RTOS_Delay_Ms使用裸机毫秒延时，避免等待时间依赖
 *         CPU主频和编译优化；调度器启动后仍可复用该逻辑。
 */
static CAN_Status_e CAN_Wait_Memory_Init(void)
{
    uint32_t elapsed_ms = 0U;

    while (DL_MCAN_isMemInitDone(CANFD0) == false)
    {
        if (elapsed_ms >= CAN_MEMORY_INIT_TIMEOUT_MS)
        {
            return CAN_STATUS_TIMEOUT;
        }

        BSP_RTOS_Delay_Ms(1U);
        elapsed_ms++;
    }

    return CAN_STATUS_OK;
}

/**
 * @brief 初始化CANFD0引脚复用
 * @note  PA26固定配置为CANFD0_CANTX，PA27固定配置为CANFD0_CANRX。
 */
static void CAN_GPIO_Init(void)
{
    DL_GPIO_initPeripheralOutputFunction(IOMUX_PINCM59,
                                         IOMUX_PINCM59_PF_CANFD0_CANTX);
    DL_GPIO_initPeripheralInputFunction(IOMUX_PINCM60,
                                        IOMUX_PINCM60_PF_CANFD0_CANRX);
}

/**
 * @brief 初始化CANFD0硬件
 * @retval CAN操作状态
 * @note  固定配置为1 Mbps经典CAN正常模式，不启用内部回环或CAN FD。
 */
static CAN_Status_e CAN_Hardware_Init(void)
{
    CAN_GPIO_Init();
    DL_MCAN_reset(CANFD0);
    DL_MCAN_enablePower(CANFD0);
    BSP_RTOS_Delay_Ms(CAN_POWER_STARTUP_DELAY_MS);
    DL_MCAN_enableModuleClock(CANFD0);
    DL_MCAN_setClockConfig(CANFD0, &can_clock_config);

    if (CAN_Wait_Memory_Init() != CAN_STATUS_OK)
    {
        return CAN_STATUS_TIMEOUT;
    }

    DL_MCAN_setOpMode(CANFD0, DL_MCAN_OPERATION_MODE_SW_INIT);
    if (CAN_Wait_Operation_Mode(DL_MCAN_OPERATION_MODE_SW_INIT) != CAN_STATUS_OK)
    {
        return CAN_STATUS_TIMEOUT;
    }

    if ((DL_MCAN_init(CANFD0, &can_init_params) != 0) || (DL_MCAN_config(CANFD0, &can_config_params) != 0) || (DL_MCAN_setBitTime(CANFD0, &can_bit_timing_1mbps) != 0) || (DL_MCAN_msgRAMConfig(CANFD0, &can_msg_ram_config) != 0) || (DL_MCAN_setExtIDAndMask(CANFD0, CAN_EXT_ID_MAX) != 0))
    {
        return CAN_STATUS_ERROR;
    }

    DL_MCAN_setOpMode(CANFD0, DL_MCAN_OPERATION_MODE_NORMAL);
    if (CAN_Wait_Operation_Mode(DL_MCAN_OPERATION_MODE_NORMAL) != CAN_STATUS_OK)
    {
        return CAN_STATUS_TIMEOUT;
    }

    DL_MCAN_enableIntr(CANFD0, CAN_INTERRUPT_MASK, true);
    DL_MCAN_selectIntrLine(CANFD0, CAN_INTERRUPT_MASK,
                           DL_MCAN_INTR_LINE_NUM_1);
    DL_MCAN_enableIntrLine(CANFD0, DL_MCAN_INTR_LINE_NUM_1, true);
    DL_MCAN_clearInterruptStatus(CANFD0, DL_MCAN_MSP_INTERRUPT_LINE1);
    DL_MCAN_enableInterrupt(CANFD0, DL_MCAN_MSP_INTERRUPT_LINE1);

    NVIC_ClearPendingIRQ(CANFD0_INT_IRQn);
    NVIC_EnableIRQ(CANFD0_INT_IRQn);

    can_hardware_initialized = 1U;
    return CAN_STATUS_OK;
}

/**
 * @brief 根据接收帧查找已注册CAN实例
 * @param id 接收帧ID
 * @retval 匹配时返回实例指针，未找到时返回空指针
 */
static CANInstance* CAN_Find_Rx_Instance(uint32_t id)
{
    uint8_t i = 0U;

    for (i = 0U; i < can_instance_count; i++)
    {
        if (can_instances[i].rx_id == id)
        {
            return &can_instances[i];
        }
    }

    return NULL;
}

/**
 * @brief 扩展MCAN的16位接收时间戳
 * @param timestamp 当前接收帧16位硬件时间戳
 * @retval 扩展后的64位时间戳，当前1 Mbps配置下单位us
 * @note  仅在接收中断中按帧顺序调用，通过检测回绕累加65536。
 */
static uint64_t CAN_Extend_Rx_Timestamp(uint16_t timestamp)
{
    if (timestamp < can_last_rx_timestamp)
    {
        can_rx_timestamp_epoch += 65536ULL;
    }

    can_last_rx_timestamp = timestamp;
    return can_rx_timestamp_epoch + timestamp;
}

/**
 * @brief 处理RX FIFO0中的全部待接收帧
 * @note  在CANFD0中断上下文执行；先复制帧数据，再确认FIFO元素并调用上层回调。
 */
static void CAN_Process_Rx_FIFO0(void)
{
    DL_MCAN_RxFIFOStatus fifo_status = {0};
    DL_MCAN_RxBufElement rx_element = {0};
    CANInstance* instance = NULL;
    uint32_t rx_id = 0U;
    uint8_t dlc = 0U;
    uint8_t i = 0U;

    fifo_status.num = DL_MCAN_RX_FIFO_NUM_0;
    DL_MCAN_getRxFIFOStatus(CANFD0, &fifo_status);

    while (fifo_status.fillLvl > 0U)
    {
        memset(&rx_element, 0, sizeof(rx_element));
        DL_MCAN_readMsgRam(CANFD0, DL_MCAN_MEM_TYPE_FIFO, 0U,
                           DL_MCAN_RX_FIFO_NUM_0, &rx_element);

        rx_id = rx_element.id;
        instance = (rx_element.xtd != 0U) ? CAN_Find_Rx_Instance(rx_id) : NULL;

        if (instance != NULL)
        {
            dlc = (rx_element.dlc > 8U) ? 8U : (uint8_t)rx_element.dlc;
            instance->rx_header.id = rx_id;
            instance->rx_header.dlc = dlc;
            memset(instance->rx_data, 0, sizeof(instance->rx_data));

            for (i = 0U; i < dlc; i++)
            {
                instance->rx_data[i] = (uint8_t)rx_element.data[i];
            }

            instance->rx_tick =
                CAN_Extend_Rx_Timestamp((uint16_t)rx_element.rxts);

            if (instance->callback != NULL)
            {
                instance->callback(instance);
            }
        }

        if (fifo_status.msgLost != 0U)
        {
            can_diagnostics.rx_fifo_lost_count++;
        }

        (void)DL_MCAN_writeRxFIFOAck(CANFD0, DL_MCAN_RX_FIFO_NUM_0,
                                     fifo_status.getIdx);
        DL_MCAN_getRxFIFOStatus(CANFD0, &fifo_status);
    }
}

/**
 * @brief 注册一个CAN接收实例
 * @param config CAN实例初始化配置单
 * @retval 成功返回静态实例指针，失败返回空指针
 */
CANInstance* CAN_Register(const CAN_Init_Config_s* config)
{
    CANInstance* instance = NULL;
    uint8_t i = 0U;

    if ((config == NULL) || (config->rx_id > CAN_EXT_ID_MAX))
    {
        return NULL;
    }

    for (i = 0U; i < can_instance_count; i++)
    {
        if (can_instances[i].rx_id == config->rx_id)
        {
            return NULL;
        }
    }

    if (can_instance_count >= CAN_INSTANCE_CNT)
    {
        return NULL;
    }

    if (can_hardware_initialized == 0U)
    {
        if (CAN_Hardware_Init() != CAN_STATUS_OK)
        {
            return NULL;
        }
    }

    instance = &can_instances[can_instance_count];
    memset(instance, 0, sizeof(*instance));
    instance->rx_id = config->rx_id;
    instance->callback = config->callback;
    instance->owner_id = config->owner_id;
    can_instance_count++;

    return instance;
}

/**
 * @brief 发送一帧29位扩展数据帧
 * @param instance 已注册的CAN实例指针
 * @param ext_id 29位扩展ID
 * @param tx_data 待发送数据
 * @param tx_len 有效数据长度，范围1..8字节
 * @retval CAN操作状态
 */
CAN_Status_e CAN_Send_Ext(CANInstance* instance, uint32_t ext_id,
                          const uint8_t* tx_data, uint8_t tx_len)
{
    DL_MCAN_TxBufElement tx_element = {0};
    uint32_t wait_count = CAN_TX_BUFFER_WAIT_COUNT;
    uint8_t i = 0U;

    if ((instance == NULL) || (tx_data == NULL) || (tx_len == 0U) || (tx_len > 8U) || (ext_id > CAN_EXT_ID_MAX) || (can_hardware_initialized == 0U))
    {
        return CAN_STATUS_INVALID_PARAM;
    }

    while (((DL_MCAN_getTxBufReqPend(CANFD0) & (1UL << CAN_TX_BUFFER_INDEX)) != 0U) && (wait_count > 0U))
    {
        wait_count--;
    }
    if (wait_count == 0U)
    {
        return CAN_STATUS_TIMEOUT;
    }

    tx_element.id = ext_id;
    tx_element.rtr = 0U;
    tx_element.xtd = 1U;
    tx_element.esi = 0U;
    tx_element.dlc = tx_len;
    tx_element.brs = 0U;
    tx_element.fdf = 0U;
    tx_element.efc = 0U;
    tx_element.mm = 0U;

    for (i = 0U; i < tx_len; i++)
    {
        tx_element.data[i] = tx_data[i];
    }

    DL_MCAN_writeMsgRam(CANFD0, DL_MCAN_MEM_TYPE_BUF,
                        CAN_TX_BUFFER_INDEX, &tx_element);
    if (DL_MCAN_TXBufAddReq(CANFD0, CAN_TX_BUFFER_INDEX) != 0)
    {
        return CAN_STATUS_ERROR;
    }

    return CAN_STATUS_OK;
}

/**
 * @brief 获取CAN控制器诊断状态
 * @param diagnostics 输出诊断结构体
 */
void CAN_Get_Diagnostics(CAN_Diagnostics_s* diagnostics)
{
    DL_MCAN_ErrCntStatus error_counters = {0};
    DL_MCAN_ProtocolStatus protocol_status = {0};
    uint32_t primask = 0U;

    if (diagnostics == NULL)
    {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    DL_MCAN_getErrCounters(CANFD0, &error_counters);
    DL_MCAN_getProtocolStatus(CANFD0, &protocol_status);
    can_diagnostics.tx_error_count = error_counters.transErrLogCnt;
    can_diagnostics.rx_error_count = error_counters.recErrCnt;
    can_diagnostics.error_passive = (uint8_t)protocol_status.errPassive;
    can_diagnostics.warning_status = (uint8_t)protocol_status.warningStatus;
    can_diagnostics.bus_off = (uint8_t)protocol_status.busOffStatus;
    can_diagnostics.last_error_code = (uint8_t)protocol_status.lastErrCode;
    *diagnostics = can_diagnostics;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/**
 * @brief CANFD0统一中断服务函数
 * @note  处理RX FIFO0新消息及协议错误状态；接收回调在本中断上下文中执行。
 */
void CANFD0_IRQHandler(void)
{
    uint32_t interrupt_status = DL_MCAN_getIntrStatus(CANFD0) & CAN_INTERRUPT_MASK;

    can_diagnostics.last_interrupt_status = interrupt_status;
    DL_MCAN_clearIntrStatus(CANFD0, interrupt_status,
                            DL_MCAN_INTR_SRC_MCAN_LINE_1);

    if ((interrupt_status & DL_MCAN_INTERRUPT_RF0L) != 0U)
    {
        can_diagnostics.rx_fifo_lost_count++;
    }

    if ((interrupt_status & DL_MCAN_INTERRUPT_RF0N) != 0U)
    {
        CAN_Process_Rx_FIFO0();
    }
}
