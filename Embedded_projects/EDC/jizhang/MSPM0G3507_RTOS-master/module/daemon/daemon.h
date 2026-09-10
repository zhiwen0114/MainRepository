/**
 ******************************************************************************
 * @file    daemon.h
 * @author  Xun Wei
 * @brief   软件守护模块结构体与接口声明
 * @note    本文件属于 module 层，使用调用者传入的单调递增微秒时间戳判断超时。
 *          模块使用固定容量静态实例池，不申请动态内存；接口禁止在中断上下文调用。
 ******************************************************************************
 */

#ifndef DAEMON_H
#define DAEMON_H

#include <stdint.h>

#define DAEMON_MAX_INSTANCE_COUNT 16U /**< Daemon 静态实例池容量上限 */

/**
 * @brief Daemon 接口状态码
 */
typedef enum
{
    DAEMON_STATUS_OK = 0U,              /**< 操作成功 */
    DAEMON_STATUS_NULL = 1U,            /**< 配置、实例或输出指针为空 */
    DAEMON_STATUS_INVALID_TIMEOUT = 2U, /**< 配置的超时时间为 0 */
    DAEMON_STATUS_POOL_FULL = 3U,       /**< 静态实例池已满 */
    DAEMON_STATUS_NOT_REGISTERED = 4U,  /**< 实例不属于当前已注册实例池 */
    DAEMON_STATUS_TIME_ROLLBACK = 5U    /**< 输入时间戳小于实例最近喂狗时间戳 */
} Daemon_Status_e;

/**
 * @brief Daemon 在线状态
 */
typedef enum
{
    DAEMON_STATE_OFFLINE = 0U, /**< 当前时间与最近喂狗时间差达到超时阈值 */
    DAEMON_STATE_ONLINE = 1U   /**< 当前仍在超时阈值内，或刚刚恢复喂狗 */
} Daemon_State_e;

/**
 * @brief Daemon 运行实例前置声明
 * @note  实例存储由 module 静态池持有，调用者不得释放或直接访问内部成员。
 */
typedef struct DaemonInstance DaemonInstance;

/**
 * @brief Daemon 状态变化回调函数类型
 * @param owner_id 注册时传入的上层对象指针，允许为空且所有权仍属于调用者
 * @param state 转换后的在线状态
 * @note  回调在触发 Daemon_Feed 或 Daemon_Update_All 的任务上下文执行，禁止阻塞，
 *        且 owner_id 指向对象的生命周期必须覆盖 Daemon 实例全生命周期。
 */
typedef void (*Daemon_State_Changed_Callback_Func)(void* owner_id, Daemon_State_e state);

/**
 * @brief Daemon 私有运行实例
 */
struct DaemonInstance
{
    uint64_t timeout_us;                                       /**< 超时时间，单位 us */
    uint64_t last_feed_us;                                     /**< 最近一次注册或喂狗时间戳，单位 us */
    void* owner_id;                                            /**< 上层对象指针，所有权仍属于调用者 */
    Daemon_State_Changed_Callback_Func state_changed_callback; /**< 状态变化回调，允许为空 */
    uint32_t feed_count;                                       /**< 累计成功喂狗次数 */
    uint32_t online_transition_count;                          /**< 累计离线恢复为在线的次数 */
    uint32_t offline_transition_count;                         /**< 累计在线转为离线的次数 */
    Daemon_State_e state;                                      /**< 当前在线状态 */
    uint8_t is_registered;                                     /**< 0 表示未注册，非 0 表示实例有效 */
};

/**
 * @brief Daemon 初始化配置单
 */
typedef struct
{
    uint64_t timeout_us;                                       /**< 超时时间，单位 us，必须大于 0 */
    void* owner_id;                                            /**< 上层对象指针，允许为空且所有权仍属于调用者 */
    Daemon_State_Changed_Callback_Func state_changed_callback; /**< 状态变化回调，允许为空 */
} Daemon_Init_Config_s;

/**
 * @brief Daemon 运行诊断快照
 */
typedef struct
{
    uint64_t timeout_us;               /**< 配置的超时时间，单位 us */
    uint64_t last_feed_us;             /**< 最近一次注册或喂狗时间戳，单位 us */
    uint32_t feed_count;               /**< 累计成功喂狗次数 */
    uint32_t online_transition_count;  /**< 累计离线恢复为在线的次数 */
    uint32_t offline_transition_count; /**< 累计在线转为离线的次数 */
    Daemon_State_e state;              /**< 当前在线状态 */
} Daemon_Diagnostics_s;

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
    DaemonInstance** instance);

/**
 * @brief  为指定软件守护实例喂狗
 * @param  instance 已注册实例指针，不允许为空
 * @param  current_us 本次有效活动的单调递增时间戳，单位 us
 * @retval DAEMON_STATUS_OK 表示喂狗成功，其他值表示实例或时间戳错误
 * @note   只有被监测对象完成一次有效活动后才应调用；从 OFFLINE 恢复时触发一次状态回调。
 */
Daemon_Status_e Daemon_Feed(DaemonInstance* instance, uint64_t current_us);

/**
 * @brief  使用同一时间戳检查全部已注册软件守护实例
 * @param  current_us 本次集中检查使用的单调递增时间戳，单位 us
 * @retval DAEMON_STATUS_OK 表示全部实例检查成功；发现时间戳倒退时返回对应错误码
 * @note   应由同一守护任务周期调用；ONLINE 到 OFFLINE 时仅触发一次状态回调。
 */
Daemon_Status_e Daemon_Update_All(uint64_t current_us);

/**
 * @brief  获取指定软件守护实例的诊断快照
 * @param  instance 已注册实例指针，不允许为空
 * @param  diagnostics 调用者持有的诊断输出，不允许为空
 * @retval DAEMON_STATUS_OK 表示读取成功，其他值表示参数或实例错误
 */
Daemon_Status_e Daemon_Get_Diagnostics(
    const DaemonInstance* instance,
    Daemon_Diagnostics_s* diagnostics);

#endif /* DAEMON_H */
