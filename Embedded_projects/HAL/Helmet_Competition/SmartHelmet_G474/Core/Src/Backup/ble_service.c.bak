/*
 * 文件名：ble_service.c
 *
 * 文件定位：
 *   JDY-23 蓝牙模块服务层。
 *
 * 本文件只负责蓝牙串口通信和 JDY-23 模块启动配置，不负责头盔业务判断。
 * 例如“手机发来了什么命令后要亮什么灯”，应该放在应用层 helmet_app.c，
 * 本文件只把蓝牙收到的数据整理出来并打印到调试串口，便于验证链路。
 *
 * 当前硬件假设：
 *   - s_ble_uart   : 连接 JDY-23 的 UART，例如 USART3。
 *   - s_debug_uart : 连接 CH340/电脑上位机的调试 UART，例如 USART2。
 *   - BLE_PWRC     : JDY-23 唤醒控制脚。
 *   - BLE_STAT     : JDY-23 连接状态脚。
 *
 * 当前接收方式：
 *   使用 HAL_UARTEx_ReceiveToIdle_DMA()。
 *   这类接收方式适合“长度不固定、帧间有停顿”的串口数据。
 *   HAL 检测到串口空闲后，会调用 HAL_UARTEx_RxEventCallback()，
 *   再由 helmet_app.c 分发到 BleService_OnRxEvent()。
 *
 * 当前新增的二进制协议：
 *   Phone -> MCU:
 *     0x1D : 手机检测到人机分离距离过远。
 *
 *   MCU -> Phone:
 *     0x1C : 语音助手确认摔倒后“需要帮助”，主控通知手机执行后续求助逻辑。
 *
 * 变量命名约定：
 *   - s_ 前缀：本文件私有的 static 全局变量。
 *   - *_uart：UART_HandleTypeDef 指针，保存 CubeMX 初始化好的串口句柄。
 *   - *_buffer：DMA 或软件处理使用的缓冲区。
 *   - *_pending：中断回调已经产生、但主循环还没处理的事件。
 */

#include "ble_service.h"

#include <stdbool.h>
#include <string.h>

#include "main.h"

/* 一行蓝牙文本的最大长度。超出后会强制截断并打印，防止数组越界。 */
#define BLE_RX_LINE_SIZE        128U

/*
 * 预留的空闲刷新时间。
 *
 * 当前实现已经依靠 ReceiveToIdle_DMA 的 IDLE 事件切分数据，
 * 因此这个宏暂时未使用，保留给后续如果要做“超时拼包”时使用。
 */
#define BLE_RX_IDLE_FLUSH_MS    50U

/* USART DMA 接收缓冲区长度。JDY-23 普通透传命令一般远小于 128 字节。 */
#define BLE_RX_DMA_BUFFER_SIZE  128U

/* 蓝牙二进制命令队列长度。当前命令很少，8 个槽位足够吸收短时间连续事件。 */
#define BLE_CMD_QUEUE_SIZE      8U

/*
 * 是否每次 MCU 上电都重新配置 JDY-23。
 *
 * 当前工程需要把模块写成 STARTEN0 开机睡眠模式，所以这里默认打开。
 * 确认配置成功并烧录稳定后，也可以改成 0，让 MCU reset 时跳过 AT 配置。
 *
 * STARTEN0 的含义来自 JDY-23 手册：
 *   - 开机睡眠，有广播；
 *   - 连接后唤醒并进入透传；
 *   - PWRC 低电平可临时唤醒；
 *   - PWRC 唤醒后 10 秒内无数据/未连接，会自动再次睡眠。
 */
#define BLE_FORCE_AT_CONFIG_ON_BOOT  1U

/* AT 指令等待返回的单字节超时。只在强制配置模式下使用。 */
#define BLE_AT_RX_TIMEOUT_MS         80U

/* 调试串口打印超时。这里故意较短，避免 BLE 日志长时间占用主循环。 */
#define BLE_DEBUG_TX_TIMEOUT_MS      20U

/* JDY-23 蓝牙模块使用的串口句柄，由 BleService_Init() 传入。 */
static UART_HandleTypeDef *s_ble_uart = NULL;

/* 调试打印串口句柄，由 BleService_Init() 传入。 */
static UART_HandleTypeDef *s_debug_uart = NULL;

/*
 * 蓝牙串口 DMA 接收缓冲区。
 *
 * DMA 会直接把 USART 收到的字节写到这个数组。
 * 因为 DMA 在后台工作，所以缓冲区必须是 static，不能是局部变量。
 */
static uint8_t s_ble_rx_dma_buffer[BLE_RX_DMA_BUFFER_SIZE];

/*
 * 蓝牙单字节命令环形队列。
 *
 * 为什么需要队列：
 *   UART DMA 回调只表示“收到一段数据”，真正业务处理在主循环里做。
 *   如果手机连续发送多个命令，队列可以避免主循环尚未处理时覆盖旧命令。
 */
static volatile uint8_t s_cmd_queue[BLE_CMD_QUEUE_SIZE];
static volatile uint8_t s_cmd_write_index = 0U;
static volatile uint8_t s_cmd_read_index = 0U;

/*
 * 蓝牙 TX DMA 状态。
 *
 * s_ble_tx_byte:
 *   DMA 发送用的静态字节。不能用局部变量，因为 HAL_UART_Transmit_DMA()
 *   启动后立即返回，真正发送在后台完成。
 *
 * s_tx_busy:
 *   true 表示 USART3_TX DMA 正在发送上一条命令，新命令需要稍后重试。
 */
static uint8_t s_ble_tx_byte = 0U;
static volatile bool s_tx_busy = false;

/*
 * s_rx_event_pending 是“收到一段蓝牙数据，等待主循环处理”的标志。
 *
 * 置位位置：
 *   BleService_OnRxEvent()，即 HAL 串口空闲接收回调分发后。
 *
 * 清零位置：
 *   BleService_Task()，主循环真正处理完这段数据后。
 */
static volatile bool s_rx_event_pending = false;

/* s_rx_event_size 记录本次 ReceiveToIdle_DMA 事件收到的字节数。 */
static volatile uint16_t s_rx_event_size = 0U;

/*
 * 判断一个蓝牙原始字节是否属于当前定义的手机命令。
 *
 * 返回 true:
 *   该字节是业务层需要处理的二进制命令。
 *
 * 返回 false:
 *   普通透传文本、调试字符或未知字节，不进入命令队列。
 */
static bool BleService_IsKnownCommand(uint8_t cmd)
{
  switch (cmd)
  {
    case BLE_FROM_PHONE_SEPARATION_FAR:
      return true;

    default:
      return false;
  }
}

/*
 * 将手机发来的有效命令写入环形队列。
 *
 * 队列满时丢弃最旧命令，保留最新命令。
 * 原因：
 *   手机端报警更关心最新状态；旧命令如果长期排队，反而会造成迟到动作。
 */
static void BleService_QueueCommand(uint8_t cmd)
{
  uint8_t next_write;

  if (!BleService_IsKnownCommand(cmd))
  {
    return;
  }

  next_write = (uint8_t)((s_cmd_write_index + 1U) % BLE_CMD_QUEUE_SIZE);
  if (next_write == s_cmd_read_index)
  {
    s_cmd_read_index = (uint8_t)((s_cmd_read_index + 1U) % BLE_CMD_QUEUE_SIZE);
  }

  s_cmd_queue[s_cmd_write_index] = cmd;
  s_cmd_write_index = next_write;
}

/*
 * 阻塞式调试打印。
 *
 * 参数：
 *   text : 要发到电脑调试串口的 C 字符串。
 *
 * 为什么这里允许阻塞：
 *   这个函数主要用于蓝牙初始化 AT 配置和调试输出，数据量很小。
 *   超时也设置得较短，不会长期卡住系统。
 */
static void BleService_DebugPrintBlocking(const char *text)
{
  if ((text == NULL) || (s_debug_uart == NULL))
  {
    return;
  }

  (void)HAL_UART_Transmit(s_debug_uart, (uint8_t *)text, strlen(text), BLE_DEBUG_TX_TIMEOUT_MS);
}

#if BLE_FORCE_AT_CONFIG_ON_BOOT
/*
 * 发送一条 JDY-23 AT 指令，并把返回值打印到调试串口。
 *
 * 参数：
 *   cmd : 完整 AT 指令字符串，必须包含 \r\n。
 *
 * 当前只在 BLE_FORCE_AT_CONFIG_ON_BOOT=1 时编译。
 * 这是初始化配置路径，不属于正常运行时高频逻辑。
 */
static void BleService_SendAtCommand(const char *cmd)
{
  uint8_t rx_buf[64] = {0};
  uint16_t rx_len = 0U;
  uint8_t ch = 0U;

  if ((cmd == NULL) || (s_ble_uart == NULL))
  {
    return;
  }

  BleService_DebugPrintBlocking("[BLE TX] ");
  BleService_DebugPrintBlocking(cmd);

  /*
   * 发送新的 AT 指令前，先清掉蓝牙串口中可能残留的旧数据。
   * 如果不清空，上一条指令没读完的字节会混到下一条指令的返回值里。
   */
  while (HAL_UART_Receive(s_ble_uart, &ch, 1U, 0U) == HAL_OK)
  {
  }

  /*
   * 向 JDY-23 发送 AT 指令。
   * 使用阻塞发送是因为 AT 配置只在上电初始化阶段做，命令长度也很短。
   */
  (void)HAL_UART_Transmit(s_ble_uart, (uint8_t *)cmd, strlen(cmd), BLE_DEBUG_TX_TIMEOUT_MS);

  /*
   * JDY-23 的 AT 返回通常以 \r\n 结束。
   * 这里按字节读到 \n 为止，比一次性接收固定长度更可靠。
   */
  while (rx_len < (sizeof(rx_buf) - 1U))
  {
    if (HAL_UART_Receive(s_ble_uart, &ch, 1U, BLE_AT_RX_TIMEOUT_MS) != HAL_OK)
    {
      break;
    }

    rx_buf[rx_len++] = ch;
    if (ch == '\n')
    {
      break;
    }
  }

  BleService_DebugPrintBlocking("[BLE RX] ");
  if (rx_len > 0U)
  {
    BleService_DebugPrintBlocking((char *)rx_buf);
  }
  else
  {
    BleService_DebugPrintBlocking("NO_REPLY");
  }
  BleService_DebugPrintBlocking("\r\n");
}
#endif

/*
 * 启动蓝牙串口 ReceiveToIdle DMA 接收。
 *
 * 这个函数在两个场景会调用：
 *   1. BleService_Init() 初始化结束后启动第一次接收。
 *   2. BleService_Task() 处理完上一段数据后重新启动下一次接收。
 *
 * 注意：
 *   HAL_UARTEx_ReceiveToIdle_DMA() 一次启动只对应一次接收事件。
 *   收到 IDLE 回调后，需要再次调用本函数，才能继续接收后续数据。
 */
static void BleService_StartReceiveToIdleDma(void)
{
  if (s_ble_uart == NULL)
  {
    return;
  }

  if (HAL_UARTEx_ReceiveToIdle_DMA(s_ble_uart,
                                   s_ble_rx_dma_buffer,
                                   sizeof(s_ble_rx_dma_buffer)) != HAL_OK)
  {
    return;
  }

  /*
   * 蓝牙数据按“空闲中断/缓冲区满”处理即可，不需要半传输回调。
   * 禁用 HT 可以减少无意义中断。
   */
  if (s_ble_uart->hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(s_ble_uart->hdmarx, DMA_IT_HT);
  }
}

/*
 * 处理一段蓝牙接收数据。
 *
 * 参数：
 *   data : DMA 缓冲区数据首地址。
 *   len  : 本次有效字节数。
 *
 * 处理策略：
 *   - 遇到 \r 直接忽略。
 *   - 遇到 \n 或行缓冲满，就认为一行结束并打印。
 *   - 如果 ReceiveToIdle 已经切出一段数据但没有换行，也直接打印，方便手机端测试短字符串。
 */
static void BleService_ProcessReceivedBytes(const uint8_t *data, uint16_t len)
{
  static char rx_line[BLE_RX_LINE_SIZE];
  static uint16_t rx_len = 0U;

  if (data == NULL || len == 0U)
  {
    return;
  }

  for (uint16_t i = 0U; i < len; i++)
  {
    uint8_t ch = data[i];

    /*
     * 先处理二进制命令。
     *
     * 注意：
     *   0x1D 不是 ASCII 字符串 "1D"，而是单字节二进制值。
     *   因此必须直接扫描 DMA 原始字节，不能只按文本行解析。
     */
    if (BleService_IsKnownCommand(ch))
    {
      BleService_QueueCommand(ch);
      continue;
    }

    if (ch == '\r')
    {
      continue;
    }

    if ((ch == '\n') || (rx_len >= (BLE_RX_LINE_SIZE - 1U)))
    {
      rx_line[rx_len] = '\0';
      BleService_DebugPrintBlocking("[BLE DATA] ");
      BleService_DebugPrintBlocking(rx_line);
      BleService_DebugPrintBlocking("\r\n");
      rx_len = 0U;
    }
    else
    {
      rx_line[rx_len++] = (char)ch;
    }
  }

  /*
   * ReceiveToIdle_DMA 已经按串口空闲切段。
   * 如果这一段没有换行，也直接打印，便于手机端发送普通短字符串测试。
   */
  if (rx_len > 0U)
  {
    rx_line[rx_len] = '\0';
    BleService_DebugPrintBlocking("[BLE DATA] ");
    BleService_DebugPrintBlocking(rx_line);
    BleService_DebugPrintBlocking("\r\n");
    rx_len = 0U;
  }
}

void BleService_Init(UART_HandleTypeDef *ble_uart, UART_HandleTypeDef *debug_uart)
{
  GPIO_PinState stat_pin;

  /*
   * 保存外部传入的串口句柄。
   * 句柄本身由 CubeMX 生成并初始化，本模块不负责配置波特率、引脚复用等底层参数。
   */
  s_ble_uart = ble_uart;
  s_debug_uart = debug_uart;
  s_rx_event_pending = false;
  s_rx_event_size = 0U;
  s_cmd_write_index = 0U;
  s_cmd_read_index = 0U;
  s_tx_busy = false;
  s_ble_tx_byte = 0U;

  if (s_ble_uart == NULL)
  {
    BleService_DebugPrintBlocking("[BLE] UART handle is NULL\r\n");
    return;
  }

  /*
   * BLE_PWRC 是 JDY-23 的唤醒脚。
   *
   * STARTEN0 低功耗模式下：
   *   - 平时保持高电平，让模块按“开机睡眠/广播”策略省电；
   *   - 需要发送 AT 指令时，先拉低 PWRC，把模块唤醒；
   *   - 配置完成后重新拉高 PWRC，避免主控一直强制模块保持唤醒。
   */
  HAL_GPIO_WritePin(BLE_PWRC_GPIO_Port, BLE_PWRC_Pin, GPIO_PIN_SET);

#if BLE_FORCE_AT_CONFIG_ON_BOOT
  /*
   * 只有需要重新写 JDY-23 参数时才进入这里。
   * 这段会阻塞启动流程，因此不建议作为日常默认路径。
   */
  HAL_Delay(200);
  HAL_GPIO_WritePin(BLE_PWRC_GPIO_Port, BLE_PWRC_Pin, GPIO_PIN_RESET);
  HAL_Delay(100);

  BleService_SendAtCommand("AT+VER\r\n");
  BleService_SendAtCommand("AT+HOSTEN0\r\n");
  BleService_SendAtCommand("AT+STARTEN0\r\n");
  BleService_SendAtCommand("AT+ADVIN1\r\n");
  BleService_SendAtCommand("AT+NAMEHelmetG4\r\n");
  BleService_SendAtCommand("AT+ENLOG1\r\n");
  BleService_SendAtCommand("AT+RST\r\n");

  HAL_Delay(600);

  /*
   * STARTEN0 会让模块进入“开机睡眠，有广播”的低功耗策略。
   * AT+RST 后不再做一长串查询，避免模块复位/睡眠窗口内查询不稳定。
   */

  HAL_GPIO_WritePin(BLE_PWRC_GPIO_Port, BLE_PWRC_Pin, GPIO_PIN_SET);
#else
  /*
   * 快速启动路径：
   *   不发 AT 指令，不复位蓝牙模块。
   *   这样 MCU reset 后不会再因为蓝牙初始化卡住 2~4 秒。
   *
   * 前提：JDY-23 已经至少成功配置过一次：
   *   HOSTEN=0、STARTEN=0、ADVIN=1、NAME=HelmetG4、ENLOG=1。
   */
  BleService_DebugPrintBlocking("[BLE] fast start, skip AT config\r\n");
#endif

  stat_pin = HAL_GPIO_ReadPin(BLE_STAT_GPIO_Port, BLE_STAT_Pin);
  BleService_DebugPrintBlocking("[BLE STAT PIN] ");
  BleService_DebugPrintBlocking((stat_pin == GPIO_PIN_SET) ? "HIGH\r\n" : "LOW\r\n");

  BleService_StartReceiveToIdleDma();
}

bool BleService_ReadCommand(uint8_t *cmd)
{
  if (cmd == NULL)
  {
    return false;
  }

  /*
   * 队列读写索引可能被主循环和接收处理路径访问。
   * 这里用短临界区保证读索引更新过程不会被打断。
   */
  __disable_irq();
  if (s_cmd_read_index == s_cmd_write_index)
  {
    __enable_irq();
    return false;
  }

  *cmd = s_cmd_queue[s_cmd_read_index];
  s_cmd_read_index = (uint8_t)((s_cmd_read_index + 1U) % BLE_CMD_QUEUE_SIZE);
  __enable_irq();

  return true;
}

bool BleService_SendCommandDma(uint8_t cmd)
{
  if (s_ble_uart == NULL || s_tx_busy)
  {
    return false;
  }

  /*
   * DMA 发送必须使用 static 存储。
   * 如果这里传入局部变量地址，函数返回后 DMA 仍在访问该地址，会导致发送内容不稳定。
   */
  s_ble_tx_byte = cmd;
  s_tx_busy = true;

  if (HAL_UART_Transmit_DMA(s_ble_uart, &s_ble_tx_byte, 1U) != HAL_OK)
  {
    s_tx_busy = false;
    return false;
  }

  return true;
}

void BleService_Task(void)
{
  uint16_t len = 0U;

  if (s_ble_uart == NULL)
  {
    return;
  }

  if (!s_rx_event_pending)
  {
    return;
  }

  /*
   * 临界区：
   *   s_rx_event_pending 和 s_rx_event_size 会在中断回调中被修改。
   *   主循环取走它们时短暂关中断，避免读到一半被新事件打断。
   */
  __disable_irq();
  len = s_rx_event_size;
  s_rx_event_size = 0U;
  s_rx_event_pending = false;
  __enable_irq();

  if (len > sizeof(s_ble_rx_dma_buffer))
  {
    len = sizeof(s_ble_rx_dma_buffer);
  }

  BleService_ProcessReceivedBytes(s_ble_rx_dma_buffer, len);
  BleService_StartReceiveToIdleDma();
}

/*
 * 蓝牙串口 ReceiveToIdle 事件入口。
 *
 * 参数：
 *   huart : HAL 回调传入的串口句柄。
 *   size  : 本次 DMA 缓冲区内有效字节数。
 *
 * 注意：
 *   HAL_UARTEx_RxEventCallback() 是全局回调，雷达、蓝牙、语音都可能走进来。
 *   所以必须先判断 huart == s_ble_uart。
 */
void BleService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
  if (huart != s_ble_uart)
  {
    return;
  }

  s_rx_event_size = size;
  s_rx_event_pending = true;
}

void BleService_OnTxComplete(UART_HandleTypeDef *huart)
{
  if (huart == s_ble_uart)
  {
    s_tx_busy = false;
  }
}

/*
 * 蓝牙串口错误处理入口。
 *
 * 典型错误：
 *   - ORE：上一次数据没取走，新数据又来了。
 *   - FE/NE/PE：帧错误、噪声错误、校验错误。
 *
 * 当前策略：
 *   清掉 pending 状态，然后重新启动 ReceiveToIdle DMA。
 */
void BleService_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart != s_ble_uart)
  {
    return;
  }

  s_rx_event_pending = false;
  s_rx_event_size = 0U;
  s_tx_busy = false;
  BleService_StartReceiveToIdleDma();
}
