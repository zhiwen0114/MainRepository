/*
 * 文件名：voice_service.c
 *
 * 文件定位：
 *   ASRPRO 语音助手串口服务层。
 *
 * 本文件负责：
 *   1. 通过 UART4 ReceiveToIdle DMA 接收 ASRPRO 发来的单字节命令。
 *   2. 把识别到的有效命令放入环形队列，供 helmet_app.c 读取。
 *   3. 通过 UART DMA 向 ASRPRO 发送播报/提示命令。
 *
 * 本文件不负责：
 *   - 语音命令对应的具体业务动作。
 *   - 跌倒、雷达、姿态不正的判断。
 *
 * 协议特点：
 *   大多数命令是单字节。
 *   电量播报是两字节：0x1A + 0xXX，其中 0xXX 是 0~99 的百分制电量。
 *
 * 变量命名约定：
 *   - s_ 前缀表示本文件私有 static 全局变量。
 *   - rx 表示接收方向 ASRPRO -> MCU。
 *   - tx 表示发送方向 MCU -> ASRPRO。
 *   - queue 表示软件环形队列。
 */

#include "voice_service.h"

#include <string.h>

/* UART4 ReceiveToIdle DMA 接收缓冲区长度。单字节协议下 16 字节已足够。 */
#define VOICE_RX_DMA_BUFFER_SIZE     16U

/* 语音命令环形队列长度。用于暂存 ASRPRO 连续发来的命令。 */
#define VOICE_CMD_QUEUE_SIZE         8U

/* MCU -> ASRPRO DMA 发送缓冲区长度。当前最长协议是 2 字节，这里留 8 字节余量。 */
#define VOICE_TX_DMA_BUFFER_SIZE     8U

/* ASRPRO UART 句柄，通常由 main.c 传入 &huart4。 */
static UART_HandleTypeDef *s_voice_uart = NULL;

/*
 * ReceiveToIdle DMA writes the raw UART4 bytes into this buffer.
 * 中文说明：
 *   UART4 DMA 会把收到的原始字节直接写入该数组。
 *   缓冲区必须是 static，确保 DMA 后台访问期间内存一直有效。
 */
static uint8_t s_rx_dma_buffer[VOICE_RX_DMA_BUFFER_SIZE];

/* 接收事件待处理标志，由回调置位，由 VoiceService_Task() 清零。 */
static volatile bool s_rx_event_pending = false;

/* 本次 ReceiveToIdle 事件收到的有效字节数。 */
static volatile uint16_t s_rx_event_size = 0U;

/*
 * Commands are single bytes, so a tiny ring queue is enough.
 * 中文说明：
 *   语音命令都是单字节，所以不需要复杂帧解析。
 *   环形队列用于避免“主循环还没处理，下一条命令又来了”时丢失命令。
 */
static volatile uint8_t s_cmd_queue[VOICE_CMD_QUEUE_SIZE];

/* 环形队列写索引，指向下一次写入位置。 */
static volatile uint8_t s_cmd_write_index = 0U;

/* 环形队列读索引，指向下一次读取位置。 */
static volatile uint8_t s_cmd_read_index = 0U;

/*
 * DMA TX uses static storage because the byte must stay valid until complete.
 * 中文说明：
 *   HAL_UART_Transmit_DMA() 启动后立即返回，真正发送由 DMA 后台完成。
 *   因此发送字节不能是局部变量，必须放在 static 全局变量中。
 */
static volatile bool s_tx_busy = false;
static uint8_t s_tx_buffer[VOICE_TX_DMA_BUFFER_SIZE];

/*
 * 启动 UART4 ReceiveToIdle DMA 接收。
 *
 * 该函数在初始化、处理完一段接收数据、串口错误恢复时都会调用。
 */
static void VoiceService_StartReceiveToIdleDma(void)
{
  if (s_voice_uart == NULL)
  {
    return;
  }

  if (HAL_UARTEx_ReceiveToIdle_DMA(s_voice_uart,
                                   s_rx_dma_buffer,
                                   sizeof(s_rx_dma_buffer)) != HAL_OK)
  {
    return;
  }

  if (s_voice_uart->hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(s_voice_uart->hdmarx, DMA_IT_HT);
  }
}

/*
 * 判断一个字节是否属于已定义的 ASRPRO -> MCU 命令。
 *
 * 返回 true:
 *   命令在 voice_service.h 中有明确宏定义，允许进入队列。
 *
 * 返回 false:
 *   未知字节会被丢弃，避免噪声或乱码影响应用层状态机。
 */
static bool VoiceService_IsKnownCommand(uint8_t cmd)
{
  switch (cmd)
  {
    case VOICE_FROM_ASR_BATTERY_QUERY:
    case VOICE_FROM_ASR_SOS_NEED_HELP:
    case VOICE_FROM_ASR_SOS_CANCEL:
    case VOICE_FROM_ASR_LEFT_TURN:
    case VOICE_FROM_ASR_RIGHT_TURN:
    case VOICE_FROM_ASR_HAZARD_ON:
    case VOICE_FROM_ASR_LEFT_TURN_OFF:
    case VOICE_FROM_ASR_RIGHT_TURN_OFF:
    case VOICE_FROM_ASR_HAZARD_OFF:
      return true;

    default:
      return false;
  }
}

/*
 * 将一条有效语音命令写入环形队列。
 *
 * 队列满时的策略：
 *   丢弃最旧命令，保留最新命令。
 *
 * 原因：
 *   语音控制更关心用户最新意图。
 *   例如用户先说“左转”又马上说“关闭左转”，旧命令不应长期堵住新命令。
 */
static void VoiceService_QueueCommand(uint8_t cmd)
{
  uint8_t next_write;

  if (!VoiceService_IsKnownCommand(cmd))
  {
    return;
  }

  next_write = (uint8_t)((s_cmd_write_index + 1U) % VOICE_CMD_QUEUE_SIZE);
  if (next_write == s_cmd_read_index)
  {
    /* Queue full: drop the oldest command, keep the newest user request. */
    s_cmd_read_index = (uint8_t)((s_cmd_read_index + 1U) % VOICE_CMD_QUEUE_SIZE);
  }

  s_cmd_queue[s_cmd_write_index] = cmd;
  s_cmd_write_index = next_write;
}

void VoiceService_Init(UART_HandleTypeDef *huart)
{
  /*
   * 保存 UART 句柄并清空所有接收/发送状态。
   */
  s_voice_uart = huart;
  s_rx_event_pending = false;
  s_rx_event_size = 0U;
  s_cmd_write_index = 0U;
  s_cmd_read_index = 0U;
  s_tx_busy = false;
  memset(s_tx_buffer, 0, sizeof(s_tx_buffer));

  memset(s_rx_dma_buffer, 0, sizeof(s_rx_dma_buffer));
  VoiceService_StartReceiveToIdleDma();
}

void VoiceService_Task(void)
{
  uint16_t len = 0U;

  if (s_voice_uart == NULL || !s_rx_event_pending)
  {
    return;
  }

  /*
   * s_rx_event_pending 和 s_rx_event_size 由 UART 回调修改。
   * 主循环取走它们时使用短临界区，避免读写竞争。
   */
  __disable_irq();
  len = s_rx_event_size;
  s_rx_event_size = 0U;
  s_rx_event_pending = false;
  __enable_irq();

  if (len > sizeof(s_rx_dma_buffer))
  {
    len = sizeof(s_rx_dma_buffer);
  }

  for (uint16_t i = 0U; i < len; i++)
  {
    VoiceService_QueueCommand(s_rx_dma_buffer[i]);
  }

  VoiceService_StartReceiveToIdleDma();
}

bool VoiceService_SendCommandDma(uint8_t cmd)
{
  return VoiceService_SendBytesDma(&cmd, 1U);
}

bool VoiceService_SendBytesDma(const uint8_t *data, uint16_t len)
{
  if (s_voice_uart == NULL || s_tx_busy)
  {
    return false;
  }

  if (data == NULL || len == 0U || len > sizeof(s_tx_buffer))
  {
    return false;
  }

  /*
   * 把待发送字节复制到 static 缓冲区，再交给 DMA。
   *
   * 原因：
   *   HAL_UART_Transmit_DMA() 启动后立即返回，真正发送由 DMA 后台完成。
   *   如果直接发送调用者的局部数组，函数返回后内存可能已经失效。
   */
  memcpy(s_tx_buffer, data, len);
  s_tx_busy = true;

  if (HAL_UART_Transmit_DMA(s_voice_uart, s_tx_buffer, len) != HAL_OK)
  {
    s_tx_busy = false;
    return false;
  }

  return true;
}

bool VoiceService_ReadCommand(uint8_t *cmd)
{
  if (cmd == NULL)
  {
    return false;
  }

  /*
   * 环形队列读写索引可能在主循环和中断相关路径中同时访问，
   * 这里短暂关中断，保证读索引更新是原子的。
   */
  __disable_irq();
  if (s_cmd_read_index == s_cmd_write_index)
  {
    __enable_irq();
    return false;
  }

  *cmd = s_cmd_queue[s_cmd_read_index];
  s_cmd_read_index = (uint8_t)((s_cmd_read_index + 1U) % VOICE_CMD_QUEUE_SIZE);
  __enable_irq();

  return true;
}

void VoiceService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
  if (huart != s_voice_uart)
  {
    return;
  }

  if (size > sizeof(s_rx_dma_buffer))
  {
    size = sizeof(s_rx_dma_buffer);
  }

  s_rx_event_size = size;
  s_rx_event_pending = true;
}

void VoiceService_OnTxComplete(UART_HandleTypeDef *huart)
{
  if (huart == s_voice_uart)
  {
    s_tx_busy = false;
  }
}

void VoiceService_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart != s_voice_uart)
  {
    return;
  }

  s_tx_busy = false;
  s_rx_event_pending = false;
  s_rx_event_size = 0U;
  VoiceService_StartReceiveToIdleDma();
}
