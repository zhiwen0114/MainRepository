/**
 ******************************************************************************
 * @file    message_center.h
 * @author  Xun Wei
 * @brief   最新值消息中心接口声明
 * @note    本文件属于 module 层，用于在任务之间传递只关心最新值的状态消息。
 *          每个话题只保存一份最新数据，不提供 FIFO 历史消息；模块使用静态内存，
 *          运行期接口禁止在中断上下文中调用。
 ******************************************************************************
 */

#ifndef MESSAGE_CENTER_H
#define MESSAGE_CENTER_H

#include <stdint.h>

#define MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH 32U /**< 话题名称最大有效字符数，不包含结尾 '\0' */
#define MESSAGE_CENTER_MAX_TOPIC_COUNT 12U       /**< 静态话题池容量，范围 1..12 */
#define MESSAGE_CENTER_MAX_SUBSCRIBER_COUNT 24U  /**< 静态订阅者池容量，范围 1..24 */
#define MESSAGE_CENTER_MAX_DATA_SIZE 64U         /**< 单个话题最大数据长度，单位 byte */

typedef struct MessageCenterPublisherInstance MessageCenterPublisherInstance;
typedef struct MessageCenterSubscriberInstance MessageCenterSubscriberInstance;

/**
 * @brief 消息中心 module 返回状态
 */
typedef enum
{
    MESSAGE_CENTER_STATUS_OK = 0U,                   /**< 操作成功 */
    MESSAGE_CENTER_STATUS_NULL = 1U,                 /**< 输入、输出或句柄指针为空 */
    MESSAGE_CENTER_STATUS_NOT_INIT = 2U,             /**< 消息中心尚未初始化 */
    MESSAGE_CENTER_STATUS_INVALID_NAME = 3U,         /**< 话题名称为空字符串、过长或未正确结束 */
    MESSAGE_CENTER_STATUS_INVALID_DATA_SIZE = 4U,    /**< 数据长度为 0 或超过静态缓存上限 */
    MESSAGE_CENTER_STATUS_DATA_SIZE_MISMATCH = 5U,   /**< 同名话题或收发缓冲区的数据长度不一致 */
    MESSAGE_CENTER_STATUS_TOPIC_POOL_FULL = 6U,      /**< 静态话题池已经耗尽 */
    MESSAGE_CENTER_STATUS_SUBSCRIBER_POOL_FULL = 7U, /**< 静态订阅者池已经耗尽 */
    MESSAGE_CENTER_STATUS_INVALID_HANDLE = 8U,       /**< 句柄不属于当前消息中心静态池 */
    MESSAGE_CENTER_STATUS_NO_MESSAGE = 9U,           /**< 话题尚未发布过有效消息 */
    MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE = 10U,      /**< 订阅者已经读取当前最新版本 */
    MESSAGE_CENTER_STATUS_REGISTRY_FROZEN = 11U      /**< 注册表已经冻结，禁止继续注册 */
} MessageCenter_Status_e;

/**
 * @brief  初始化唯一消息中心实例
 * @retval MESSAGE_CENTER_STATUS_OK 表示初始化成功
 * @note   本函数会清空全部话题、订阅者和消息；必须在注册及任务收发开始前调用。
 */
uint8_t MessageCenter_Init(void);

/**
 * @brief  冻结消息中心注册表
 * @retval MESSAGE_CENTER_STATUS_OK 表示冻结成功；未初始化返回 MESSAGE_CENTER_STATUS_NOT_INIT
 * @note   冻结后禁止继续注册发布者或订阅者，已有句柄仍可正常收发消息。
 */
uint8_t MessageCenter_Freeze_Registry(void);

/**
 * @brief  注册指定话题的发布者句柄
 * @param  name 以 '\0' 结尾的话题名称，只在调用期间访问
 * @param  data_size 话题数据长度，单位 byte，范围 1..MESSAGE_CENTER_MAX_DATA_SIZE
 * @param  publisher 输出发布者句柄，不允许为空；句柄由 module 静态池持有，重新初始化后失效
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示参数、初始化状态或资源错误
 * @note   同名话题已经存在时要求数据长度完全一致，并返回同一个话题句柄。
 */
uint8_t MessageCenter_Register_Publisher(
    const char* name,
    uint16_t data_size,
    MessageCenterPublisherInstance** publisher);

/**
 * @brief  注册指定话题的订阅者句柄
 * @param  name 以 '\0' 结尾的话题名称，只在调用期间访问
 * @param  data_size 话题数据长度，单位 byte，范围 1..MESSAGE_CENTER_MAX_DATA_SIZE
 * @param  subscriber 输出订阅者句柄，不允许为空；句柄由 module 静态池持有，重新初始化后失效
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示参数、初始化状态或资源错误
 * @note   每次成功调用都会分配独立订阅者状态；同名话题的数据长度必须完全一致。
 */
uint8_t MessageCenter_Register_Subscriber(
    const char* name,
    uint16_t data_size,
    MessageCenterSubscriberInstance** subscriber);

/**
 * @brief  发布指定话题的最新消息
 * @param  publisher MessageCenter_Register_Publisher() 返回的句柄
 * @param  data 待发布数据，只在调用期间读取，不允许为空
 * @param  data_size 输入数据长度，单位 byte，必须与注册长度完全一致
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示句柄、参数或状态错误
 * @note   新消息会直接覆盖旧消息；本函数禁止在中断上下文中调用。
 */
uint8_t MessageCenter_Publish(
    MessageCenterPublisherInstance* publisher,
    const void* data,
    uint16_t data_size);

/**
 * @brief  读取订阅者尚未消费的最新消息
 * @param  subscriber MessageCenter_Register_Subscriber() 返回的句柄
 * @param  data 用于接收消息的缓冲区，不允许为空
 * @param  data_size 输出缓冲区长度，单位 byte，必须与注册长度完全一致
 * @retval MESSAGE_CENTER_STATUS_OK 表示读取成功；MESSAGE_CENTER_STATUS_NO_MESSAGE 表示尚无消息；
 *         MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE 表示当前最新消息已经读取；其他值表示参数或句柄错误
 * @note   成功读取后会推进该订阅者的已读版本；本函数禁止在中断上下文中调用。
 */
uint8_t MessageCenter_Receive(
    MessageCenterSubscriberInstance* subscriber,
    void* data,
    uint16_t data_size);

#endif /* MESSAGE_CENTER_H */
