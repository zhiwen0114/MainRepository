/**
 ******************************************************************************
 * @file    daemon.c
 * @author  Xun Wei
 * @brief   软件守护模块实现
 * @note    本实现使用固定容量静态实例池，并通过 BSP 临界区保护跨任务共享状态。
 ******************************************************************************
 */

#include "daemon.h"

#include <stddef.h>
#include <string.h>

#include "bsp_rtos.h"

static DaemonInstance daemon_instances[DAEMON_MAX_INSTANCE_COUNT] = {0}; /**< Daemon 静态实例池 */
static uint8_t daemon_instance_count = 0U;                               /**< 已注册实例数量，范围 0..DAEMON_MAX_INSTANCE_COUNT */

/**
 * @brief  在已进入临界区的前提下检查实例是否属于已注册实例池
 * @param  instance 待检查实例指针，允许为空
 * @retval 1 表示实例已注册，0 表示实例无效
 */
static uint8_t Daemon_Is_Registered_Locked(const DaemonInstance* instance)
{
    uint8_t index = 0U;

    if (instance == NULL)
    {
        return 0U;
    }

    for (index = 0U; index < daemon_instance_count; index++)
    {
        if ((instance == &daemon_instances[index]) && (daemon_instances[index].is_registered != 0U))
        {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief  注册一个软件守护实例
 * @param  config 初始化配置单，只在调用期间读取，不允许为空
 * @param  current_us 注册时的单调递增时间戳，单位 us
 * @param  instance 输出已注册实例指针，不允许为空；实例由 module 静态池持有
 * @retval DAEMON_STATUS_OK 表示注册成功，其他值表示参数或资源错误
 * @note   新实例从 ONLINE 状态开始，current_us 同时作为首次喂狗基准。
 */
Daemon_Status_e Daemon_Register(
    const Daemon_Init_Config_s* config,
    uint64_t current_us,
    DaemonInstance** instance)
{
    DaemonInstance* new_instance = NULL;
    uint32_t interrupt_state = 0U;

    if ((config == NULL) || (instance == NULL))
    {
        return DAEMON_STATUS_NULL;
    }
    if (config->timeout_us == 0U)
    {
        return DAEMON_STATUS_INVALID_TIMEOUT;
    }

    *instance = NULL;
    interrupt_state = BSP_RTOS_Enter_Critical();
    if (daemon_instance_count >= DAEMON_MAX_INSTANCE_COUNT)
    {
        BSP_RTOS_Exit_Critical(interrupt_state);
        return DAEMON_STATUS_POOL_FULL;
    }

    new_instance = &daemon_instances[daemon_instance_count];
    memset(new_instance, 0, sizeof(*new_instance));
    new_instance->timeout_us = config->timeout_us;
    new_instance->last_feed_us = current_us;
    new_instance->owner_id = config->owner_id;
    new_instance->state_changed_callback = config->state_changed_callback;
    new_instance->state = DAEMON_STATE_ONLINE;
    new_instance->is_registered = 1U;
    daemon_instance_count++;
    *instance = new_instance;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return DAEMON_STATUS_OK;
}

/**
 * @brief  为指定软件守护实例喂狗
 * @param  instance 已注册实例指针，不允许为空
 * @param  current_us 本次有效活动的单调递增时间戳，单位 us
 * @retval DAEMON_STATUS_OK 表示喂狗成功，其他值表示实例或时间戳错误
 * @note   状态回调在退出临界区后执行，避免上层逻辑延长关中断时间。
 */
Daemon_Status_e Daemon_Feed(DaemonInstance* instance, uint64_t current_us)
{
    Daemon_State_Changed_Callback_Func callback = NULL;
    void* owner_id = NULL;
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();

    if (Daemon_Is_Registered_Locked(instance) == 0U)
    {
        BSP_RTOS_Exit_Critical(interrupt_state);
        return (instance == NULL) ? DAEMON_STATUS_NULL : DAEMON_STATUS_NOT_REGISTERED;
    }
    if (current_us < instance->last_feed_us)
    {
        BSP_RTOS_Exit_Critical(interrupt_state);
        return DAEMON_STATUS_TIME_ROLLBACK;
    }

    instance->last_feed_us = current_us;
    instance->feed_count++;
    if (instance->state == DAEMON_STATE_OFFLINE)
    {
        instance->state = DAEMON_STATE_ONLINE;
        instance->online_transition_count++;
        callback = instance->state_changed_callback;
        owner_id = instance->owner_id;
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    if (callback != NULL)
    {
        callback(owner_id, DAEMON_STATE_ONLINE);
    }

    return DAEMON_STATUS_OK;
}

/**
 * @brief  使用同一时间戳检查全部已注册软件守护实例
 * @param  current_us 本次集中检查使用的单调递增时间戳，单位 us
 * @retval DAEMON_STATUS_OK 表示全部实例检查成功；发现时间戳倒退时返回对应错误码
 * @note   每个实例分别使用短临界区；状态回调始终在退出临界区后执行。
 */
Daemon_Status_e Daemon_Update_All(uint64_t current_us)
{
    Daemon_Status_e status = DAEMON_STATUS_OK;
    Daemon_State_Changed_Callback_Func callback = NULL;
    void* owner_id = NULL;
    uint32_t interrupt_state = 0U;
    uint8_t index = 0U;
    uint8_t instance_count = 0U;

    interrupt_state = BSP_RTOS_Enter_Critical();
    instance_count = daemon_instance_count;
    BSP_RTOS_Exit_Critical(interrupt_state);

    for (index = 0U; index < instance_count; index++)
    {
        callback = NULL;
        owner_id = NULL;
        interrupt_state = BSP_RTOS_Enter_Critical();

        if (current_us < daemon_instances[index].last_feed_us)
        {
            status = DAEMON_STATUS_TIME_ROLLBACK;
        } else if ((daemon_instances[index].state == DAEMON_STATE_ONLINE) && ((current_us - daemon_instances[index].last_feed_us) >= daemon_instances[index].timeout_us))
        {
            daemon_instances[index].state = DAEMON_STATE_OFFLINE;
            daemon_instances[index].offline_transition_count++;
            callback = daemon_instances[index].state_changed_callback;
            owner_id = daemon_instances[index].owner_id;
        }
        BSP_RTOS_Exit_Critical(interrupt_state);

        if (callback != NULL)
        {
            callback(owner_id, DAEMON_STATE_OFFLINE);
        }
    }

    return status;
}

/**
 * @brief  获取指定软件守护实例的诊断快照
 * @param  instance 已注册实例指针，不允许为空
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval DAEMON_STATUS_OK 表示读取成功，其他值表示参数或实例错误
 */
Daemon_Status_e Daemon_Get_Diagnostics(
    const DaemonInstance* instance,
    Daemon_Diagnostics_s* diagnostics)
{
    uint32_t interrupt_state = 0U;

    if ((instance == NULL) || (diagnostics == NULL))
    {
        return DAEMON_STATUS_NULL;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (Daemon_Is_Registered_Locked(instance) == 0U)
    {
        BSP_RTOS_Exit_Critical(interrupt_state);
        return DAEMON_STATUS_NOT_REGISTERED;
    }

    diagnostics->timeout_us = instance->timeout_us;
    diagnostics->last_feed_us = instance->last_feed_us;
    diagnostics->feed_count = instance->feed_count;
    diagnostics->online_transition_count = instance->online_transition_count;
    diagnostics->offline_transition_count = instance->offline_transition_count;
    diagnostics->state = instance->state;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return DAEMON_STATUS_OK;
}
