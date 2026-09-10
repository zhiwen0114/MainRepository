/**
 ******************************************************************************
 * @file    bsp_time.c
 * @author  Xun Wei
 * @brief   全局微秒时间戳 BSP 实现
 * @note    当前实现独占 MSPM0G3507 的 TIMG12，以 10 MHz 频率向上循环计数，
 *          读取时将原始计数统一换算为微秒。
 ******************************************************************************
 */

#include "bsp_time.h"

#include "ti_msp_dl_config.h"
#include "zf_driver_timer.h"

#define BSP_TIME_TIMER_CLOCK_DIVIDE DL_TIMER_CLOCK_DIVIDE_8 /**< TIMG12 时钟分频：80 MHz / 8 = 10 MHz */
#define BSP_TIME_TIMER_PRESCALE 0U                          /**< TIMG12 无预分频器，配置结构体中必须保持为 0 */
#define BSP_TIME_TICKS_PER_US 10ULL                         /**< 10 MHz 原始计数换算到 1 us 所需计数值 */
#define BSP_TIME_COUNTER_RANGE_TICKS (1ULL << 32U)          /**< 32 位硬件计数器完整周期，单位原始 tick */
#define BSP_TIME_SECONDS_PER_US 0.000001f                   /**< 微秒换算到秒的比例 */

/**
 * @brief 全局时间戳 BSP 私有运行实例
 */
typedef struct
{
    uint64_t epoch_ticks;  /**< 已识别完整硬件回绕累计的原始 tick 数，1 tick 为 0.1 us */
    uint32_t last_counter; /**< 上一次读取的 TIMG12 原始计数值，1 tick 为 0.1 us */
    uint8_t initialized;   /**< 0 表示未初始化，非 0 表示 TIMG12 已开始计数 */
} BSP_TimeInstance;

static BSP_TimeInstance bsp_time_instance = {0}; /**< 全局时间戳 BSP 私有单例 */

/**
 * @brief  初始化全局微秒时间戳
 * @retval BSP_TIME_STATUS_OK 初始化成功或已经初始化
 * @retval BSP_TIME_STATUS_TIMER_BUSY TIMG12 已被其他类型的定时器功能占用
 * @note   TIMG12 不具备 8 位预分频器，因此使用 80 MHz / 8 得到 10 MHz 原始计数，
 *         BSP_Time_Get_Us 负责将原始计数换算为微秒。
 */
uint8_t BSP_Time_Init(void)
{
    DL_Timer_ClockConfig clock_config =
        {
            .clockSel = DL_TIMER_CLOCK_BUSCLK,
            .divideRatio = BSP_TIME_TIMER_CLOCK_DIVIDE,
            .prescale = BSP_TIME_TIMER_PRESCALE};
    DL_Timer_TimerConfig timer_config =
        {
            .timerMode = DL_TIMER_TIMER_MODE_PERIODIC_UP,
            .period = UINT32_MAX,
            .startTimer = DL_TIMER_STOP,
            .genIntermInt = DL_TIMER_INTERM_INT_DISABLED,
            .counterVal = 0U};

    if (bsp_time_instance.initialized != 0U)
    {
        return BSP_TIME_STATUS_OK;
    }

    if ((timer_funciton_check(TIM_G12, TIMER_FUNCTION_TIMER) == 0U) || DL_TimerG_isRunning(TIMG12))
    {
        return BSP_TIME_STATUS_TIMER_BUSY;
    }

    DL_TimerG_enableClock(TIMG12);
    DL_TimerG_setClockConfig(TIMG12, &clock_config);
    DL_TimerG_initTimerMode(TIMG12, &timer_config);

    bsp_time_instance.epoch_ticks = 0U;
    bsp_time_instance.last_counter = 0U;
    bsp_time_instance.initialized = 1U;

    DL_TimerG_startCounter(TIMG12);

    return BSP_TIME_STATUS_OK;
}

/**
 * @brief  获取从 BSP_Time_Init 完成后开始累计的全局时间戳
 * @return 单调递增时间戳，单位 us；未初始化时返回 0
 * @note   临界区用于保证任务与中断并发读取时，回绕扩展状态不会被重复更新。
 */
uint64_t BSP_Time_Get_Us(void)
{
    uint32_t primask = 0U;
    uint32_t current_counter = 0U;
    uint64_t timestamp_ticks = 0U;

    if (bsp_time_instance.initialized == 0U)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();

    current_counter = DL_TimerG_getTimerCount(TIMG12);
    if (current_counter < bsp_time_instance.last_counter)
    {
        bsp_time_instance.epoch_ticks += BSP_TIME_COUNTER_RANGE_TICKS;
    }

    bsp_time_instance.last_counter = current_counter;
    timestamp_ticks = bsp_time_instance.epoch_ticks + current_counter;

    __set_PRIMASK(primask);

    return timestamp_ticks / BSP_TIME_TICKS_PER_US;
}

/**
 * @brief  获取同一调用者相邻两次调用之间的时间间隔
 * @param  last_time_us 调用者持有的上次时间戳，单位us；首次使用前必须清零，允许为空
 * @return 时间间隔，单位s；首次调用、时间戳未初始化、空指针或时间戳倒退时返回0.0f
 * @note   本函数会在每次有效调用时更新last_time_us。调用者持有时间基准可以避免不同任务、
 *         控制器或算法实例之间共享并覆盖同一份历史时间。
 */
float BSP_Time_Get_Delta_T(uint64_t* last_time_us)
{
    uint64_t current_time_us = 0U;
    uint64_t delta_time_us = 0U;

    if (last_time_us == NULL)
    {
        return 0.0f;
    }

    current_time_us = BSP_Time_Get_Us();
    if (current_time_us == 0U)
    {
        return 0.0f;
    }

    if (*last_time_us == 0U)
    {
        *last_time_us = current_time_us;
        return 0.0f;
    }

    if (current_time_us < *last_time_us)
    {
        *last_time_us = current_time_us;
        return 0.0f;
    }

    delta_time_us = current_time_us - *last_time_us;
    *last_time_us = current_time_us;

    return (float)delta_time_us * BSP_TIME_SECONDS_PER_US;
}
