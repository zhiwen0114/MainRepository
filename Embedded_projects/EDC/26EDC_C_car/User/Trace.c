#include "Trace.h"
#include "ti_msp_dl_config.h"
#include "OLED.h"
#include "digital_line_tracker.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * 8 路巡线模块 I2C 协议参数：
 * 1. 0x12 是 7 位从机地址，传给 DriverLib 时不需要左移；
 * 2. 先向模块写入寄存器地址 0x30，再读取 1 字节探头状态。
 */
#define TRACE_I2C_ADDRESS              (0x12U)
#define TRACE_STATE_REGISTER           (0x30U)

/*
 * 模块返回的原始数据为低电平有效：原始位为 0 表示对应探头检测到黑线。
 * 根据说明书，X1 对应 bit7，X8 对应 bit0，例如 X1 检测到黑线时
 * 原始数据应为 0b01111111。控制算法会把原始数据取反，统一转换成
 * “1 表示检测到黑线”的 activeSensors，便于后续判断和加权计算。
 */
#define TRACE_ACTIVE_LOW               (1U)

/*
 * I2C 轮询参数。BUSCLK 为 32 MHz、I2C 为 100 kHz 时，1000 个 CPU
 * 周期约等于 3 个 I2C 时钟周期，用于规避 MSPM0 I2C_ERR_13 勘误。
 * 超时计数可以防止模块未上电、接线错误或总线被拉低时程序永久卡死。
 */
#define TRACE_I2C_POLL_DELAY_CYCLES    (1000U)
#define TRACE_I2C_TIMEOUT_LOOPS        (10000U)

/** @brief 通信失败后跳过两个10 ms周期，避免故障总线被连续高频访问 */
#define TRACE_RETRY_DELAY_TICKS        (2U)

/* 保存最近一次原始数据和巡线偏差，便于 OLED、VOFA 或调试器观察。 */
volatile uint8_t gTraceRawData = 0xFFU;
volatile float gTraceLineError = 0.0f;

/** @brief 红外I2C失败累计值，仅在一次完整读取失败后增加一次 */
volatile uint32_t gTraceCommunicationErrorCount = 0U;

/** @brief 红外I2C故障后的剩余退避周期数 */
static uint8_t traceRetryDelayTicks = 0U;

/** @brief 最近一次循迹传感器解码结果 */
static Trace_Result_s traceLastResult = {
    .raw_data = 0xFFU,
    .active_sensors = 0x00U,
    .active_count = 0U,
    .segment_count = 0U,
    .position = 0.0f,
    .status = TRACE_LINE_STATUS_COMMUNICATION_ERROR,
};

/**
 * @brief 解析八路数字循迹位图
 * @param rawData 模块原始位图，X1=bit7、X8=bit0
 * @param result 用于接收解码结果的指针，不允许为空
 * @retval true 解码完成
 * @retval false result 为空
 * @note 本函数不访问硬件，可用于调试器或离线输入固定图案验证解码逻辑。
 */
bool Trace_DecodeSensorBits(uint8_t rawData, Trace_Result_s *result)
{
    DigitalLineTracker_Result_s decoded = {0};
    uint8_t activeSensors;

    if (result == NULL) {
        return false;
    }

    result->raw_data = rawData;
#if TRACE_ACTIVE_LOW
    activeSensors = (uint8_t)~rawData;
#else
    activeSensors = rawData;
#endif
    if (DigitalLineTracker_Decode(activeSensors, &decoded) !=
        DIGITAL_LINE_TRACKER_STATUS_OK) {
        return false;
    }

    result->active_sensors = decoded.active_sensors;
    result->active_count = decoded.active_count;
    result->segment_count = decoded.segment_count;
    result->position = decoded.position;
    switch (decoded.status) {
        case DIGITAL_LINE_TRACKER_LINE_VALID:
            result->status = TRACE_LINE_STATUS_VALID;
            break;
        case DIGITAL_LINE_TRACKER_LINE_LOST:
            result->status = TRACE_LINE_STATUS_LOST;
            break;
        case DIGITAL_LINE_TRACKER_LINE_ALL_ACTIVE:
            result->status = TRACE_LINE_STATUS_ALL_BLACK;
            break;
        case DIGITAL_LINE_TRACKER_LINE_DISCONTINUOUS:
        default:
            result->status = TRACE_LINE_STATUS_DISCONTINUOUS;
            break;
    }

    return true;
}

/**
 * @brief 读取并解析一次八路循迹传感器数据
 * @retval true I2C 读取及数据解析成功
 * @retval false I2C 读取失败，最近结果状态已置为通信错误
 * @note 本函数只更新传感器结果，不会控制电机，可在停车状态下调用。
 */
bool Trace_Update(void)
{
    uint8_t rawData;

    /*
     * 故障后短暂跳过总线访问，期间持续报告通信错误并保持电机安全停转。
     * 这样总线被拉低时不会在每个10 ms周期重复执行完整超时轮询。
     */
    if (traceRetryDelayTicks > 0U) {
        traceRetryDelayTicks--;
        traceLastResult.status = TRACE_LINE_STATUS_COMMUNICATION_ERROR;
        gTraceLineError = 0.0f;
        return false;
    }

    if (!Trace_ReadSensors(&rawData)) {
        /*
         * 复位并重新配置I2C控制器，清除NACK、仲裁丢失或异常传输状态。
         * 外部线路恢复后，下一次允许访问的控制周期即可重新读取传感器。
         */
        gTraceCommunicationErrorCount++;
        traceRetryDelayTicks = TRACE_RETRY_DELAY_TICKS;
        DL_I2C_resetControllerTransfer(Trace_INST);
        DL_I2C_disableController(Trace_INST);
        SYSCFG_DL_Trace_init();
        traceLastResult.status = TRACE_LINE_STATUS_COMMUNICATION_ERROR;
        gTraceLineError = 0.0f;
        return false;
    }

    gTraceRawData = rawData;
    (void)Trace_DecodeSensorBits(rawData, &traceLastResult);
    if (traceLastResult.status == TRACE_LINE_STATUS_VALID) {
        gTraceLineError = traceLastResult.position;
    } else {
        gTraceLineError = 0.0f;
    }
    return true;
}

/**
 * @brief 获取最近一次循迹传感器解码结果
 * @param result 用于接收结果的指针，为空时不执行复制
 * @note 调试期接口，用于通过 VOFA 或调试器观察线路状态；功能收敛后应改为正式实例接口。
 */
void Trace_GetLastResult(Trace_Result_s *result)
{
    if (result != NULL) {
        *result = traceLastResult;
    }
}

/* 等待 I2C 控制器空闲，超时后复位本次传输状态。 */
static bool Trace_WaitIdle(void)
{
    uint32_t timeout = TRACE_I2C_TIMEOUT_LOOPS;

    while ((DL_I2C_getControllerStatus(Trace_INST) &
            DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) {
        if (--timeout == 0U) {
            DL_I2C_resetControllerTransfer(Trace_INST);
            return false;
        }
    }

    return true;
}

static bool Trace_WaitTransfer(uint32_t doneInterrupt)
{
    uint32_t timeout = TRACE_I2C_TIMEOUT_LOOPS;
    const uint32_t errorInterrupt = DL_I2C_INTERRUPT_CONTROLLER_NACK |
                                    DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST;

    /* MSPM0 I2C_ERR_13 勘误处理：轮询传输状态前必须先延时。 */
    delay_cycles(TRACE_I2C_POLL_DELAY_CYCLES);

    while (timeout-- > 0U) {
        uint32_t interruptStatus = DL_I2C_getRawInterruptStatus(
            Trace_INST, doneInterrupt | errorInterrupt);

        /* NACK、仲裁丢失或控制器错误都表示本次数据不可使用。 */
        if ((interruptStatus & errorInterrupt) != 0U ||
            (DL_I2C_getControllerStatus(Trace_INST) &
             DL_I2C_CONTROLLER_STATUS_ERROR) != 0U) {
            DL_I2C_clearInterruptStatus(Trace_INST, errorInterrupt);
            DL_I2C_resetControllerTransfer(Trace_INST);
            return false;
        }

        /* 只在对应的发送完成或接收完成标志出现后报告成功。 */
        if ((interruptStatus & doneInterrupt) != 0U) {
            DL_I2C_clearInterruptStatus(Trace_INST, doneInterrupt);
            return true;
        }
    }

    DL_I2C_resetControllerTransfer(Trace_INST);
    return false;
}

/**
 * 从 0x30 寄存器读取 8 路巡线探头的数字状态。
 *
 * 完整时序为：等待总线空闲 -> 发送寄存器地址 0x30 -> 等待发送完成 ->
 * 再次等待总线空闲 -> 接收 1 字节数据。发送和接收均带超时及错误检查，
 * 因此模块异常时调用者可以停车，而不是继续使用上一次的旧数据。
 *
 * @param sensorBits 用于接收模块的原始位图，其中 X1=bit7、X8=bit0。
 * @return I2C 传输成功返回 true，发生超时或总线错误时返回 false。
 */
bool Trace_ReadSensors(uint8_t *sensorBits)
{
    uint8_t reg = TRACE_STATE_REGISTER;
    const uint32_t errorInterrupt = DL_I2C_INTERRUPT_CONTROLLER_NACK |
                                    DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST;

    /* 输出指针无效或总线长期不空闲时，不启动新的传输。 */
    if (sensorBits == NULL || !Trace_WaitIdle()) {
        return false;
    }

    /* 清除上一次发送残留，再把寄存器地址写入控制器 TX FIFO。 */
    DL_I2C_flushControllerTXFIFO(Trace_INST);
    DL_I2C_clearInterruptStatus(Trace_INST,
        DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | errorInterrupt);
    if (DL_I2C_fillControllerTXFIFO(Trace_INST, &reg, 1U) != 1U) {
        return false;
    }

    /* 第一阶段：向从机 0x12 发送要读取的寄存器地址 0x30。 */
    DL_I2C_startControllerTransfer(Trace_INST, TRACE_I2C_ADDRESS,
        DL_I2C_CONTROLLER_DIRECTION_TX, 1U);
    if (!Trace_WaitTransfer(DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) ||
        !Trace_WaitIdle()) {
        return false;
    }

    /* 第二阶段：清空 RX FIFO，并从同一从机读取 1 字节状态。 */
    DL_I2C_flushControllerRXFIFO(Trace_INST);
    DL_I2C_clearInterruptStatus(Trace_INST,
        DL_I2C_INTERRUPT_CONTROLLER_RX_DONE | errorInterrupt);
    DL_I2C_startControllerTransfer(Trace_INST, TRACE_I2C_ADDRESS,
        DL_I2C_CONTROLLER_DIRECTION_RX, 1U);
    if (!Trace_WaitTransfer(DL_I2C_INTERRUPT_CONTROLLER_RX_DONE) ||
        DL_I2C_isControllerRXFIFOEmpty(Trace_INST)) {
        return false;
    }

    /* 只有 RX FIFO 确实收到数据后才更新调用者的变量。 */
    *sensorBits = DL_I2C_receiveControllerData(Trace_INST);
    return true;
}

/**
 * 在 OLED 上显示巡线模块的 I2C 状态和 8 路探头数据。
 *
 * RAW 行显示模块返回的原始位图，BLK 行中 1 表示对应探头检测到黑线。
 * OLED 字库仅支持 ASCII，因此屏幕标签使用英文缩写。
 *
 * @return 读取并显示成功时返回 true，I2C 读取失败时返回 false。
 */
bool Trace_ShowOnOLED(void)
{
    static bool layoutInitialized = false;
    uint8_t rawData;
    uint8_t blackLineData;

    /* 固定标签只绘制一次，后续刷新仅更新变化的数据，减少 OLED I2C 占用。 */
    if (!layoutInitialized) {
        OLED_ShowString(1, 1, "I2C:   HEX:     ");
        OLED_ShowString(2, 1, "X1 2 3 4 5 6 7 8");
        OLED_ShowString(3, 1, "RAW:            ");
        OLED_ShowString(4, 1, "BLK:            ");
        layoutInitialized = true;
    }

    /* 通信失败时用 ERR 和短横线明确表示当前数据无效。 */
    if (!Trace_ReadSensors(&rawData)) {
        OLED_ShowString(1, 5, "ERR");
        OLED_ShowString(1, 12, "--");
        OLED_ShowString(3, 5, "--------");
        OLED_ShowString(4, 5, "--------");
        return false;
    }

    gTraceRawData = rawData;
#if TRACE_ACTIVE_LOW
    /* 转换后 BLK 行中的 1 与实际检测到黑线的探头一一对应。 */
    blackLineData = (uint8_t) ~rawData;
#else
    blackLineData = rawData;
#endif

    OLED_ShowString(1, 5, "OK ");
    OLED_ShowHexNum(1, 12, rawData, 2);
    OLED_ShowBinNum(3, 5, rawData, 8);
    OLED_ShowBinNum(4, 5, blackLineData, 8);
    return true;
}
