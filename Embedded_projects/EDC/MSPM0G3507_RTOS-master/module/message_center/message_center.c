/**
 ******************************************************************************
 * @file    message_center.c
 * @author  Xun Wei
 * @brief   最新值消息中心实现
 * @note    本文件使用静态话题池、静态订阅者池和版本号实现最新值消息传递，
 *          通过 BSP RTOS 临界区保护任务间共享状态，不使用动态内存。
 ******************************************************************************
 */

#include "message_center.h"

#include <string.h>

#include "bsp_rtos.h"

/**
 * @brief 消息中心内部话题与发布句柄实例
 */
struct MessageCenterPublisherInstance
{
    char topic_name[MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH + 1U]; /**< 以 '\0' 结尾的话题名称 */
    uint8_t latest_data[MESSAGE_CENTER_MAX_DATA_SIZE];          /**< 当前最新消息静态缓存，单位 byte */
    uint32_t version;                                           /**< 成功发布后递增的消息版本号 */
    uint16_t data_size;                                         /**< 话题固定数据长度，单位 byte */
    uint8_t has_message;                                        /**< 0 表示尚无有效消息，非 0 表示已有消息 */
};

/**
 * @brief 消息中心内部订阅者运行实例
 */
struct MessageCenterSubscriberInstance
{
    MessageCenterPublisherInstance* topic; /**< 关联话题指针，由消息中心静态池持有，初始化前有效 */
    uint32_t last_seen_version;            /**< 最近一次成功读取的话题版本号 */
};

/**
 * @brief 消息中心唯一运行实例
 */
typedef struct
{
    MessageCenterPublisherInstance topics[MESSAGE_CENTER_MAX_TOPIC_COUNT];            /**< 静态话题对象池 */
    MessageCenterSubscriberInstance subscribers[MESSAGE_CENTER_MAX_SUBSCRIBER_COUNT]; /**< 静态订阅者对象池 */
    uint16_t topic_count;                                                             /**< 当前已分配话题数量，范围 0..MESSAGE_CENTER_MAX_TOPIC_COUNT */
    uint16_t subscriber_count;                                                        /**< 当前已分配订阅者数量，范围 0..MESSAGE_CENTER_MAX_SUBSCRIBER_COUNT */
    uint8_t registry_frozen;                                                          /**< 0 表示允许注册，非 0 表示注册表已经冻结 */
    uint8_t initialized;                                                              /**< 0 表示尚未初始化，非 0 表示已经初始化 */
} MessageCenterInstance;

static MessageCenterInstance message_center_instance = {0}; /**< 消息中心唯一私有运行实例 */

/**
 * @brief  获取受限范围内的话题名称长度
 * @param  name 以 '\0' 结尾的话题名称，不允许为空
 * @retval 返回 0..MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH 表示有效长度，返回更大值表示名称过长
 * @note   只读取允许的最大名称范围及其结尾字符，避免对异常字符串执行无界扫描。
 */
static uint16_t MessageCenter_Get_Bounded_Name_Length(const char* name)
{
    uint16_t length = 0U;

    while ((length <= MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH) && (name[length] != '\0'))
    {
        length++;
    }

    return length;
}

/**
 * @brief  按名称查找已注册话题
 * @param  name 已经完成合法性检查的话题名称
 * @retval 找到时返回话题实例指针，否则返回 NULL
 */
static MessageCenterPublisherInstance* MessageCenter_Find_Topic(const char* name)
{
    uint16_t index = 0U;

    for (index = 0U; index < message_center_instance.topic_count; index++)
    {
        if (strncmp(
                message_center_instance.topics[index].topic_name,
                name,
                MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH + 1U)
            == 0)
        {
            return &message_center_instance.topics[index];
        }
    }

    return NULL;
}

/**
 * @brief  检查发布者句柄是否属于当前已注册话题池
 * @param  publisher 待检查的发布者句柄
 * @retval 属于当前话题池返回 1，否则返回 0
 */
static uint8_t MessageCenter_Is_Valid_Publisher(const MessageCenterPublisherInstance* publisher)
{
    uint16_t index = 0U;

    for (index = 0U; index < message_center_instance.topic_count; index++)
    {
        if (publisher == &message_center_instance.topics[index])
        {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief  检查订阅者句柄是否属于当前已注册订阅者池
 * @param  subscriber 待检查的订阅者句柄
 * @retval 属于当前订阅者池返回 1，否则返回 0
 */
static uint8_t MessageCenter_Is_Valid_Subscriber(const MessageCenterSubscriberInstance* subscriber)
{
    uint16_t index = 0U;

    for (index = 0U; index < message_center_instance.subscriber_count; index++)
    {
        if (subscriber == &message_center_instance.subscribers[index])
        {
            return 1U;
        }
    }

    return 0U;
}

/**
 * @brief  在已进入临界区的前提下查找或创建话题
 * @param  name 已经完成合法性检查的话题名称
 * @param  name_length 话题名称有效字符数，范围 1..MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH
 * @param  data_size 话题数据长度，单位 byte
 * @param  topic 输出话题指针，不允许为空
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示长度不一致或话题池耗尽
 */
static uint8_t MessageCenter_Get_Or_Create_Topic(
    const char* name,
    uint16_t name_length,
    uint16_t data_size,
    MessageCenterPublisherInstance** topic)
{
    MessageCenterPublisherInstance* existing_topic = MessageCenter_Find_Topic(name);

    if (existing_topic != NULL)
    {
        if (existing_topic->data_size != data_size)
        {
            return MESSAGE_CENTER_STATUS_DATA_SIZE_MISMATCH;
        }

        *topic = existing_topic;
        return MESSAGE_CENTER_STATUS_OK;
    }

    if (message_center_instance.topic_count >= MESSAGE_CENTER_MAX_TOPIC_COUNT)
    {
        return MESSAGE_CENTER_STATUS_TOPIC_POOL_FULL;
    }

    *topic = &message_center_instance.topics[message_center_instance.topic_count];
    message_center_instance.topic_count++;
    memset(*topic, 0, sizeof(**topic));
    memcpy((*topic)->topic_name, name, name_length);
    (*topic)->topic_name[name_length] = '\0';
    (*topic)->data_size = data_size;

    return MESSAGE_CENTER_STATUS_OK;
}

/**
 * @brief  初始化唯一消息中心实例
 * @retval MESSAGE_CENTER_STATUS_OK 表示初始化成功
 * @note   本函数会清空全部话题、订阅者和消息；必须在注册及任务收发开始前调用。
 */
uint8_t MessageCenter_Init(void)
{
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();

    memset(&message_center_instance, 0, sizeof(message_center_instance));
    message_center_instance.initialized = 1U;
    BSP_RTOS_Exit_Critical(interrupt_state);

    return MESSAGE_CENTER_STATUS_OK;
}

/**
 * @brief  冻结消息中心注册表
 * @retval MESSAGE_CENTER_STATUS_OK 表示冻结成功；未初始化返回 MESSAGE_CENTER_STATUS_NOT_INIT
 * @note   冻结后禁止继续注册发布者或订阅者，已有句柄仍可正常收发消息。
 */
uint8_t MessageCenter_Freeze_Registry(void)
{
    uint32_t interrupt_state = BSP_RTOS_Enter_Critical();
    uint8_t status = MESSAGE_CENTER_STATUS_OK;

    if (message_center_instance.initialized == 0U)
    {
        status = MESSAGE_CENTER_STATUS_NOT_INIT;
    } else
    {
        message_center_instance.registry_frozen = 1U;
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    return status;
}

/**
 * @brief  注册指定话题的发布者句柄
 * @param  name 以 '\0' 结尾的话题名称，只在调用期间访问
 * @param  data_size 话题数据长度，单位 byte，范围 1..MESSAGE_CENTER_MAX_DATA_SIZE
 * @param  publisher 输出发布者句柄，不允许为空；句柄由 module 静态池持有，重新初始化后失效
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示参数、初始化状态或资源错误
 */
uint8_t MessageCenter_Register_Publisher(
    const char* name,
    uint16_t data_size,
    MessageCenterPublisherInstance** publisher)
{
    uint16_t name_length = 0U;
    uint32_t interrupt_state = 0U;
    uint8_t status = MESSAGE_CENTER_STATUS_OK;

    if ((name == NULL) || (publisher == NULL))
    {
        return MESSAGE_CENTER_STATUS_NULL;
    }
    *publisher = NULL;

    name_length = MessageCenter_Get_Bounded_Name_Length(name);
    if ((name_length == 0U) || (name_length > MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH))
    {
        return MESSAGE_CENTER_STATUS_INVALID_NAME;
    }
    if ((data_size == 0U) || (data_size > MESSAGE_CENTER_MAX_DATA_SIZE))
    {
        return MESSAGE_CENTER_STATUS_INVALID_DATA_SIZE;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (message_center_instance.initialized == 0U)
    {
        status = MESSAGE_CENTER_STATUS_NOT_INIT;
    } else if (message_center_instance.registry_frozen != 0U)
    {
        status = MESSAGE_CENTER_STATUS_REGISTRY_FROZEN;
    } else
    {
        status = MessageCenter_Get_Or_Create_Topic(name, name_length, data_size, publisher);
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    return status;
}

/**
 * @brief  注册指定话题的订阅者句柄
 * @param  name 以 '\0' 结尾的话题名称，只在调用期间访问
 * @param  data_size 话题数据长度，单位 byte，范围 1..MESSAGE_CENTER_MAX_DATA_SIZE
 * @param  subscriber 输出订阅者句柄，不允许为空；句柄由 module 静态池持有，重新初始化后失效
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示参数、初始化状态或资源错误
 */
uint8_t MessageCenter_Register_Subscriber(
    const char* name,
    uint16_t data_size,
    MessageCenterSubscriberInstance** subscriber)
{
    MessageCenterPublisherInstance* topic = NULL;
    MessageCenterSubscriberInstance* new_subscriber = NULL;
    uint16_t name_length = 0U;
    uint32_t interrupt_state = 0U;
    uint8_t status = MESSAGE_CENTER_STATUS_OK;

    if ((name == NULL) || (subscriber == NULL))
    {
        return MESSAGE_CENTER_STATUS_NULL;
    }
    *subscriber = NULL;

    name_length = MessageCenter_Get_Bounded_Name_Length(name);
    if ((name_length == 0U) || (name_length > MESSAGE_CENTER_MAX_TOPIC_NAME_LENGTH))
    {
        return MESSAGE_CENTER_STATUS_INVALID_NAME;
    }
    if ((data_size == 0U) || (data_size > MESSAGE_CENTER_MAX_DATA_SIZE))
    {
        return MESSAGE_CENTER_STATUS_INVALID_DATA_SIZE;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (message_center_instance.initialized == 0U)
    {
        status = MESSAGE_CENTER_STATUS_NOT_INIT;
    } else if (message_center_instance.registry_frozen != 0U)
    {
        status = MESSAGE_CENTER_STATUS_REGISTRY_FROZEN;
    } else if (message_center_instance.subscriber_count >= MESSAGE_CENTER_MAX_SUBSCRIBER_COUNT)
    {
        status = MESSAGE_CENTER_STATUS_SUBSCRIBER_POOL_FULL;
    } else
    {
        status = MessageCenter_Get_Or_Create_Topic(name, name_length, data_size, &topic);
        if (status == MESSAGE_CENTER_STATUS_OK)
        {
            new_subscriber = &message_center_instance.subscribers[message_center_instance.subscriber_count];
            message_center_instance.subscriber_count++;
            memset(new_subscriber, 0, sizeof(*new_subscriber));
            new_subscriber->topic = topic;
            *subscriber = new_subscriber;
        }
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    return status;
}

/**
 * @brief  发布指定话题的最新消息
 * @param  publisher MessageCenter_Register_Publisher() 返回的句柄
 * @param  data 待发布数据，只在调用期间读取，不允许为空
 * @param  data_size 输入数据长度，单位 byte，必须与注册长度完全一致
 * @retval MESSAGE_CENTER_STATUS_OK 表示成功，其他值表示句柄、参数或状态错误
 */
uint8_t MessageCenter_Publish(
    MessageCenterPublisherInstance* publisher,
    const void* data,
    uint16_t data_size)
{
    uint32_t interrupt_state = 0U;
    uint8_t status = MESSAGE_CENTER_STATUS_OK;

    if ((publisher == NULL) || (data == NULL))
    {
        return MESSAGE_CENTER_STATUS_NULL;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (message_center_instance.initialized == 0U)
    {
        status = MESSAGE_CENTER_STATUS_NOT_INIT;
    } else if (MessageCenter_Is_Valid_Publisher(publisher) == 0U)
    {
        status = MESSAGE_CENTER_STATUS_INVALID_HANDLE;
    } else if (publisher->data_size != data_size)
    {
        status = MESSAGE_CENTER_STATUS_DATA_SIZE_MISMATCH;
    } else
    {
        memcpy(publisher->latest_data, data, publisher->data_size);
        publisher->version++;
        publisher->has_message = 1U;
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    return status;
}

/**
 * @brief  读取订阅者尚未消费的最新消息
 * @param  subscriber MessageCenter_Register_Subscriber() 返回的句柄
 * @param  data 用于接收消息的缓冲区，不允许为空
 * @param  data_size 输出缓冲区长度，单位 byte，必须与注册长度完全一致
 * @retval MESSAGE_CENTER_STATUS_OK 表示读取成功，其他值表示没有新消息或参数错误
 */
uint8_t MessageCenter_Receive(
    MessageCenterSubscriberInstance* subscriber,
    void* data,
    uint16_t data_size)
{
    MessageCenterPublisherInstance* topic = NULL;
    uint32_t interrupt_state = 0U;
    uint8_t status = MESSAGE_CENTER_STATUS_OK;

    if ((subscriber == NULL) || (data == NULL))
    {
        return MESSAGE_CENTER_STATUS_NULL;
    }

    interrupt_state = BSP_RTOS_Enter_Critical();
    if (message_center_instance.initialized == 0U)
    {
        status = MESSAGE_CENTER_STATUS_NOT_INIT;
    } else if (MessageCenter_Is_Valid_Subscriber(subscriber) == 0U)
    {
        status = MESSAGE_CENTER_STATUS_INVALID_HANDLE;
    } else
    {
        topic = subscriber->topic;
        if (topic->data_size != data_size)
        {
            status = MESSAGE_CENTER_STATUS_DATA_SIZE_MISMATCH;
        } else if (topic->has_message == 0U)
        {
            status = MESSAGE_CENTER_STATUS_NO_MESSAGE;
        } else if (subscriber->last_seen_version == topic->version)
        {
            status = MESSAGE_CENTER_STATUS_NO_NEW_MESSAGE;
        } else
        {
            memcpy(data, topic->latest_data, topic->data_size);
            subscriber->last_seen_version = topic->version;
        }
    }
    BSP_RTOS_Exit_Critical(interrupt_state);

    return status;
}
