/**
 ******************************************************************************
 * @file    FreeRTOSConfig.h
 * @author  Xun Wei
 * @brief   MSPM0G3507 FreeRTOS 配置文件
 * @note    本配置用于 Cortex-M0+ / GCC / FreeRTOS Kernel V11.3.0。
 *          第一阶段仅验证任务调度，暂不启用 tickless、MPU、运行统计等高级功能。
 ******************************************************************************
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>

/* MSPM0G3507 当前模板使用 80 MHz 系统时钟。 */
#define configCPU_CLOCK_HZ                          ( 80000000UL )

/* 1 ms 一个 RTOS tick，便于 LED、串口和后续控制任务按毫秒调度。 */
#define configTICK_RATE_HZ                          ( ( TickType_t ) 1000 )

/* 调度策略 */
#define configUSE_PREEMPTION                        1
#define configUSE_TIME_SLICING                      1
#define configIDLE_SHOULD_YIELD                     1

/* Cortex-M0+ 无 FPU，第一版不启用 MPU / TrustZone / MVE。 */
#define configENABLE_FPU                            0
#define configENABLE_MPU                            0
#define configENABLE_TRUSTZONE                      0
#define configENABLE_MVE                            0

/* 任务与栈配置：单位是 word，不是 byte。Cortex-M0+ 上 128 word = 512 byte。 */
#define configMAX_PRIORITIES                        5
#define configMINIMAL_STACK_SIZE                    ( ( uint16_t ) 128 )
#define configMAX_TASK_NAME_LEN                     16
#define configTICK_TYPE_WIDTH_IN_BITS               TICK_TYPE_WIDTH_32_BITS

/* heap_4.c 使用这个堆大小。当前任务栈规模需要 12KB，MSPM0G3507 SRAM 32KB。 */
#define configTOTAL_HEAP_SIZE                       ( ( size_t ) ( 12 * 1024 ) )

/* 第一版使用 xTaskCreate 动态创建任务。 */
#define configSUPPORT_DYNAMIC_ALLOCATION            1
#define configSUPPORT_STATIC_ALLOCATION             0
#define configAPPLICATION_ALLOCATED_HEAP            0

/* Hook：第一版不启用，减少必须实现的回调函数。 */
#define configUSE_IDLE_HOOK                         0
#define configUSE_TICK_HOOK                         0
#define configUSE_MALLOC_FAILED_HOOK                0
#define configCHECK_FOR_STACK_OVERFLOW              0

/* 同步与通信能力。后续 UART/SPI/I2C 互斥、队列会用到。 */
#define configUSE_MUTEXES                           1
#define configUSE_RECURSIVE_MUTEXES                 1
#define configUSE_COUNTING_SEMAPHORES               1
#define configUSE_TASK_NOTIFICATIONS                1
#define configUSE_QUEUE_SETS                        0
#define configQUEUE_REGISTRY_SIZE                   0

/* 已经拷贝 timers.c/event_groups.c/stream_buffer.c，模板里先打开常用功能。 */
#define configUSE_TIMERS                            1
#define configTIMER_TASK_PRIORITY                   ( configMAX_PRIORITIES - 1 )
#define configTIMER_QUEUE_LENGTH                    5
#define configTIMER_TASK_STACK_DEPTH                ( configMINIMAL_STACK_SIZE )

#define configUSE_EVENT_GROUPS                      1
#define configUSE_STREAM_BUFFERS                    1
#define configMESSAGE_BUFFER_LENGTH_TYPE            size_t

/* 调试/统计功能：第一版关闭，等 LED task 跑通后再考虑打开。 */
#define configUSE_TRACE_FACILITY                    0
#define configGENERATE_RUN_TIME_STATS               0
#define configUSE_STATS_FORMATTING_FUNCTIONS        0

/* 低功耗 tickless 第一版关闭，避免和 SysTick/睡眠唤醒混在一起排错。 */
#define configUSE_TICKLESS_IDLE                     0

/* FreeRTOS V11.3.0 ARM_CM0 port 会检查 SVC/PendSV handler 是否正确安装。 */
#define configCHECK_HANDLER_INSTALLATION            1

/* Cortex-M0+ 端口不使用 port optimized task selection，保持通用路径。 */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION     0

/* 断言：先用关中断死循环，方便调试器停住。 */
#define configASSERT( x )                           \
    if( ( x ) == 0 )                                \
    {                                               \
        taskDISABLE_INTERRUPTS();                   \
        for( ;; )                                   \
        {                                           \
        }                                           \
    }

/* API 裁剪：保留第一阶段和后续常用接口。 */
#define INCLUDE_vTaskPrioritySet                    1
#define INCLUDE_uxTaskPriorityGet                   1
#define INCLUDE_vTaskDelete                         1
#define INCLUDE_vTaskSuspend                        1
#define INCLUDE_vTaskDelay                          1
#define INCLUDE_xTaskDelayUntil                     1
#define INCLUDE_xTaskGetSchedulerState              1
#define INCLUDE_xTaskGetCurrentTaskHandle           1
#define INCLUDE_uxTaskGetStackHighWaterMark         1
#define INCLUDE_xTimerPendFunctionCall              1

#endif /* FREERTOS_CONFIG_H */
