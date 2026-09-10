/**
 ******************************************************************************
 * @file    robot_task.c
 * @author  Xun Wei
 * @brief   机器人FreeRTOS任务创建与周期调度实现
 * @note    本文件集中维护任务栈、优先级和周期；任务循环只调用对应业务接口。
 ******************************************************************************
 */

#include "robot_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bsp_rtos.h"
#include "ins.h"
#include "robot.h"
#include "robot_daemon.h"
#include "robot_line_tracker_live_test.h"

#define LED_TASK_STACK_SIZE 128U           /**< LED任务栈深度，单位StackType_t */
#define MOTOR_CONTROL_TASK_STACK_SIZE 256U /**< 电机控制任务栈深度，单位StackType_t */
#define INS_TASK_STACK_SIZE 512U           /**< INS任务栈深度，单位StackType_t */
#define ROBOT_TASK_STACK_SIZE 256U         /**< 机器人核心任务栈深度，单位StackType_t */
#define VISION_TASK_STACK_SIZE 256U        /**< 视觉任务栈深度，单位StackType_t */
#define DEAMON_TASK_STACK_SIZE 256U        /**< 后台守护任务栈深度，单位StackType_t */
#define INS_TASK_PERIOD_MS 10U             /**< INS任务固定调用周期，单位ms */

#define LED_TASK_PRIORITY 1U           /**< LED任务优先级 */
#define DEAMON_TASK_PRIORITY 1U        /**< 后台守护任务优先级 */
#define VISION_TASK_PRIORITY 1U        /**< 视觉任务优先级 */
#define ROBOT_TASK_PRIORITY 2U         /**< 机器人核心任务优先级 */
#define MOTOR_CONTROL_TASK_PRIORITY 3U /**< 电机控制任务优先级 */
#define INS_TASK_PRIORITY 4U           /**< INS任务优先级 */

static TaskHandle_t led_task_handle = NULL;           /**< LED任务句柄，由FreeRTOS持有任务对象 */
static TaskHandle_t motor_control_task_handle = NULL; /**< 电机控制任务句柄，由FreeRTOS持有任务对象 */
static TaskHandle_t ins_task_handle = NULL;           /**< INS任务句柄，由FreeRTOS持有任务对象 */
static TaskHandle_t robot_task_handle = NULL;         /**< 机器人核心任务句柄，由FreeRTOS持有任务对象 */
static TaskHandle_t vision_task_handle = NULL;        /**< 视觉任务句柄，由FreeRTOS持有任务对象 */
static TaskHandle_t deamon_task_handle = NULL;        /**< 后台守护任务句柄，由FreeRTOS持有任务对象 */
static uint32_t os_task_create_flags = 0U;            /**< 调试期变量：各应用任务创建结果位图 */
static BSP_GPIOInstance led_gpio_instance[3] = {0};   /**< 调试期变量：LED任务使用的BSP GPIO测试实例 */

static void Start_LED_Task(void* argument);
static void Start_Motor_Control_Task(void* argument);
static void Start_INS_Task(void* argument);
static void Start_Robot_Task(void* argument);
static void Start_Vision_Task(void* argument);
static void Start_Deamon_Task(void* argument);

/**
 * @brief  创建RTOS应用任务
 * @note   本函数应在全部业务依赖初始化且消息中心注册表冻结后调用。
 */
void OSTask_Init(void)
{
    BaseType_t create_result = pdFAIL;

    os_task_create_flags = 0U;

    create_result = xTaskCreate(
        Start_LED_Task,
        "led",
        LED_TASK_STACK_SIZE,
        NULL,
        LED_TASK_PRIORITY,
        &led_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_LED_OK;
    }

    create_result = xTaskCreate(
        Start_Motor_Control_Task,
        "motor",
        MOTOR_CONTROL_TASK_STACK_SIZE,
        NULL,
        MOTOR_CONTROL_TASK_PRIORITY,
        &motor_control_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_MOTOR_CONTROL_OK;
    }

    create_result = xTaskCreate(
        Start_INS_Task,
        "ins",
        INS_TASK_STACK_SIZE,
        NULL,
        INS_TASK_PRIORITY,
        &ins_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_INS_OK;
    }

    create_result = xTaskCreate(
        Start_Robot_Task,
        "robot",
        ROBOT_TASK_STACK_SIZE,
        NULL,
        ROBOT_TASK_PRIORITY,
        &robot_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_ROBOT_OK;
    }

    create_result = xTaskCreate(
        Start_Vision_Task,
        "vision",
        VISION_TASK_STACK_SIZE,
        NULL,
        VISION_TASK_PRIORITY,
        &vision_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_VISION_OK;
    }

    create_result = xTaskCreate(
        Start_Deamon_Task,
        "deamon",
        DEAMON_TASK_STACK_SIZE,
        NULL,
        DEAMON_TASK_PRIORITY,
        &deamon_task_handle);
    if (create_result == pdPASS)
    {
        os_task_create_flags |= OS_TASK_CREATE_DEAMON_OK;
    }
}

/**
 * @brief  获取RTOS应用任务创建结果
 * @retval 任务创建结果位图，位定义见OSTask_Create_Flag_e
 * @note   调试期接口：仅用于确认各任务是否成功创建，任务框架稳定后应收敛为内部诊断。
 */
uint32_t OSTask_Get_Create_Flags(void)
{
    return os_task_create_flags;
}

/**
 * @brief  LED任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 * @note   当前仍保留GPIO和时基调试逻辑，后续对应业务完成后应替换为正式LED接口调用。
 */
static void Start_LED_Task(void* argument)
{
    BSP_GPIO_Init_Config_s gpio_config = {0};
    uint8_t led_level = GPIO_HIGH;
    uint16_t delay_ms = 20U;

    (void)argument;

    gpio_config.pin = B16;
    gpio_config.direction = GPO;
    gpio_config.initial_level = GPIO_LOW;
    gpio_config.mode = GPO_PUSH_PULL;

    (void)BSP_GPIO_Register(&led_gpio_instance[0], &gpio_config);
    gpio_config.pin = B15;
    (void)BSP_GPIO_Register(&led_gpio_instance[1], &gpio_config);
    gpio_config.pin = A28;
    (void)BSP_GPIO_Register(&led_gpio_instance[2], &gpio_config);

    for (;;)
    {
        delay_ms++;
        if (delay_ms > 100U)
        {
            delay_ms = 20U;
        }
        led_level = (led_level == GPIO_LOW) ? GPIO_HIGH : GPIO_LOW;
        (void)BSP_GPIO_Write(&led_gpio_instance[0], led_level);
        BSP_RTOS_Delay_Ms(delay_ms);
        (void)BSP_GPIO_Write(&led_gpio_instance[1], led_level);
        BSP_RTOS_Delay_Ms(delay_ms);
        (void)BSP_GPIO_Write(&led_gpio_instance[2], led_level);
        BSP_RTOS_Delay_Ms(delay_ms);
    }
}

/**
 * @brief  电机控制任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 * @note   当前未启用电机控制application，本任务只保留周期让出处理器。
 */
static void Start_Motor_Control_Task(void* argument)
{
    (void)argument;

    for (;;)
    {
        BSP_RTOS_Delay_Ms(10);
    }
}

/**
 * @brief  INS任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 * @note   本入口只负责10ms周期调度；当前不通知或驱动电机。
 */
static void Start_INS_Task(void* argument)
{
    TickType_t last_wake_time = 0U;
    uint8_t ins_task_status = 0U;

    (void)argument;
    last_wake_time = xTaskGetTickCount();

    for (;;)
    {
        ins_task_status = INS_Task();
        Robot_Daemon_Feed_INS(ins_task_status);
        (void)xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(INS_TASK_PERIOD_MS));
    }
}

/**
 * @brief  机器人核心任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 * @note   当前每轮执行一次GS08RA实时循迹与直角弯组合状态机；
 *         普通丢线保持零速，方向明确的直角弯执行定时直行和Yaw串级闭环转向。
 */
static void Start_Robot_Task(void* argument)
{
    (void)argument;

    for (;;)
    {
        Robot_Line_Tracker_Live_Test_Update();
        BSP_RTOS_Delay_Ms(2);
    }
}

/**
 * @brief  视觉任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 */
static void Start_Vision_Task(void* argument)
{
    (void)argument;

    for (;;)
    {
        BSP_RTOS_Delay_Ms(10);
    }
}

/**
 * @brief  后台守护任务RTOS入口
 * @param  argument FreeRTOS任务参数，当前未使用
 * @note   按10 ms固定周期调用正式INS Daemon application检测入口。
 */
static void Start_Deamon_Task(void* argument)
{
    TickType_t last_wake_time = 0U;

    (void)argument;
    last_wake_time = xTaskGetTickCount();

    for (;;)
    {
        Robot_Daemon_Update();
        (void)xTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(10));
    }
}
