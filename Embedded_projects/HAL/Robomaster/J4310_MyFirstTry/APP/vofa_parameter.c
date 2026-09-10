/**
 * @file vofa_parameter.c
 * @brief VOFA+文本参数接收、解析、范围检查和变量更新实现。
 */

#include "vofa_parameter.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 当前项目只使用UART5接收一组调参命令，因此保存一个活动接收器指针。 */
static VofaParameter_Receiver *s_active_receiver = NULL;

/** 启动下一字节接收。单字节方式逻辑直观，适合低频发送的调参命令。 */
static HAL_StatusTypeDef VofaParameter_ArmNextByte(
    VofaParameter_Receiver *receiver)
{
    return HAL_UART_Receive_IT(receiver->huart, &receiver->rx_byte, 1U);
}

/** 判断字符串剩余部分是否只有空格或制表符。 */
static bool VofaParameter_IsTrailingWhitespace(const char *text)
{
    while (*text != '\0')
    {
        if ((*text != ' ') && (*text != '\t'))
        {
            return false;
        }
        text++;
    }
    return true;
}

HAL_StatusTypeDef VofaParameter_Start(
    VofaParameter_Receiver *receiver,
    UART_HandleTypeDef *huart,
    const VofaParameter_Binding *bindings,
    size_t binding_count)
{
    if ((receiver == NULL) || (huart == NULL) ||
        (bindings == NULL) || (binding_count == 0U))
    {
        return HAL_ERROR;
    }

    memset(receiver, 0, sizeof(*receiver));
    receiver->huart = huart;
    receiver->bindings = bindings;
    receiver->binding_count = binding_count;
    s_active_receiver = receiver;

    return VofaParameter_ArmNextByte(receiver);
}

bool VofaParameter_Process(VofaParameter_Receiver *receiver)
{
    char command[VOFA_PARAMETER_LINE_CAPACITY];
    char *separator;
    char *number_end;
    float parsed_value;
    size_t binding_index;
    uint32_t previous_primask;

    if ((receiver == NULL) || (receiver != s_active_receiver) ||
        !receiver->line_ready)
    {
        return false;
    }

    /*
     * 中断可能随时到来。短暂关闭中断，把完整命令复制到主循环局部变量，
     * 随后立刻清除ready，让接收中断可以开始收集下一条命令。
     */
    previous_primask = __get_PRIMASK();
    __disable_irq();
    memcpy(command, receiver->line_buffer, sizeof(command));
    receiver->line_ready = false;
    receiver->write_index = 0U;
    if (previous_primask == 0U)
    {
        __enable_irq();
    }

    /* strchr查找第一个'='，把“OKP=25”拆成名称和数值两部分。 */
    separator = strchr(command, '=');
    if ((separator == NULL) || (separator == command) ||
        (separator[1] == '\0'))
    {
        receiver->rejected_count++;
        return false;
    }
    *separator = '\0';

    /* strtof表示String To Float，即把十进制字符串转换为float。 */
    parsed_value = strtof(separator + 1, &number_end);
    if ((number_end == (separator + 1)) ||
        !VofaParameter_IsTrailingWhitespace(number_end) ||
        !isfinite(parsed_value))
    {
        receiver->rejected_count++;
        return false;
    }

    for (binding_index = 0U;
         binding_index < receiver->binding_count;
         binding_index++)
    {
        const VofaParameter_Binding *binding = &receiver->bindings[binding_index];

        if ((binding->name != NULL) && (binding->value != NULL) &&
            (strcmp(command, binding->name) == 0))
        {
            if ((parsed_value < binding->min_value) ||
                (parsed_value > binding->max_value))
            {
                receiver->rejected_count++;
                return false;
            }

            *(binding->value) = parsed_value;
            receiver->accepted_count++;
            return true;
        }
    }

    receiver->rejected_count++;
    return false;
}

void VofaParameter_RxCpltCallback(UART_HandleTypeDef *huart)
{
    VofaParameter_Receiver *receiver = s_active_receiver;
    uint8_t received_byte;

    if ((receiver == NULL) || (huart != receiver->huart))
    {
        return;
    }

    received_byte = receiver->rx_byte;

    /* '\r'是Carriage Return（回车），忽略后可同时兼容\n和\r\n。 */
    if (received_byte == '\r')
    {
        /* 不存入命令。 */
    }
    else if (received_byte == '\n')
    {
        if (receiver->line_overflow)
        {
            receiver->overflow_count++;
            receiver->line_overflow = false;
            receiver->write_index = 0U;
        }
        else if ((receiver->write_index > 0U) && !receiver->line_ready)
        {
            receiver->line_buffer[receiver->write_index] = '\0';
            receiver->line_ready = true;
        }
    }
    else if (!receiver->line_ready && !receiver->line_overflow)
    {
        if (receiver->write_index < (VOFA_PARAMETER_LINE_CAPACITY - 1U))
        {
            receiver->line_buffer[receiver->write_index] = (char)received_byte;
            receiver->write_index++;
        }
        else
        {
            /* 本行剩余字符全部丢弃，直到收到换行后重新开始。 */
            receiver->line_overflow = true;
        }
    }

    if (VofaParameter_ArmNextByte(receiver) != HAL_OK)
    {
        receiver->uart_error_count++;
    }
}

void VofaParameter_ErrorCallback(UART_HandleTypeDef *huart)
{
    VofaParameter_Receiver *receiver = s_active_receiver;

    if ((receiver == NULL) || (huart != receiver->huart))
    {
        return;
    }

    receiver->uart_error_count++;

    /* 丢弃错误发生时未完成的半条命令，再重新启动接收。 */
    receiver->write_index = 0U;
    receiver->line_ready = false;
    receiver->line_overflow = false;
    (void)VofaParameter_ArmNextByte(receiver);
}
