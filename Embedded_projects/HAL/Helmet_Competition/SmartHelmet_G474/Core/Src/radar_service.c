/*
 * 文件名：radar_service.c
 *
 * 文件定位：
 *   LD2451 毫米波雷达服务层。
 *
 * 本文件负责：
 *   1. 初始化雷达串口 DMA 接收。
 *   2. 按 LD2451 协议发送初始化配置命令，并检查 ACK。
 *   3. 解析雷达上报帧。
 *   4. 基于雷达模块自己的 alarm 字段，做 10m 内靠近和 10~50m 快速靠近两级报警。
 *
 * 本文件不负责：
 *   - 语音播报逻辑。
 *   - WS2812 双闪逻辑。
 *   - IMU 姿态或跌倒判断。
 *
 * 与应用层的关系：
 *   helmet_app.c 可以通过 RadarService_IsApproachActive() 查询当前是否处于靠近报警状态。
 *
 * 接收方式：
 *   使用 HAL_UARTEx_ReceiveToIdle_DMA()。
 *   雷达上报帧之间存在空闲间隔，用 IDLE 事件切帧比固定长度接收更稳。
 */

#include "radar_service.h"

#include <string.h>

/*
 * 当前业务判定：
 *   LD2451 payload[1] 的 alarm == 0x01 表示模块内部已经确认“有靠近目标”。
 *   主控不再单独依赖 speed_dir 判断靠近方向，因为 V1.03 协议表和示例存在方向字节描述不一致。
 *   主控只在 alarm==1 的前提下，按距离和速度做两级业务报警。
 *
 * approach_active 是雷达服务对外输出的核心状态：
 *   - helmet_app.c 用它触发后方来车语音提醒。
 *   - helmet_app.c 用它触发 WS2812 双闪。
 */

/* 雷达 DMA 接收缓冲区。LD2451 一帧通常远小于 256 字节，这里留足余量。 */
#define RADAR_RX_BUFFER_SIZE         256U

/*
 * 是否在主控上电时主动配置 LD2451。
 *
 * 1:
 *   主控启动后会按下方宏写入检测距离、方向、速度、延时、触发次数和 SNR。
 *   每条命令都会等待 ACK，失败则停止继续配置，并转入只接收模式。
 *
 * 0:
 *   主控不写配置，只接收雷达当前保存的配置结果。
 *   LD2451 参数掉电不丢失；如果现场雷达已经用 APP 配好，设为 0 可以减少启动干预。
 */
#define RADAR_CONFIG_ON_STARTUP      1U

/* LD2451 上电稳定等待时间。手册未给精确启动时间，模板工程也使用 500ms。 */
#define RADAR_POWER_ON_DELAY_MS      500U

/*
 * 配置命令间隔。
 *
 * 即使已经检查 ACK，仍保留短间隔，避免雷达模块刚完成一次配置写入就立即收到下一条命令。
 */
#define RADAR_CONFIG_GAP_MS          20U

/*
 * 单条配置命令等待 ACK 的最长时间。
 *
 * ACK 帧很短，115200bps 下实际传输时间远小于 10ms。
 * 这里取 120ms 是为了给模块内部处理和串口调度留足余量，同时避免雷达异常时启动卡太久。
 */
#define RADAR_ACK_TIMEOUT_MS         120U

/*
 * LD2451 模块内部检测参数。
 *
 * 这些参数会写入雷达模块本身，影响模块是否输出目标，而不是只影响主控判断。
 *
 * RADAR_MODULE_MAX_DISTANCE_M:
 *   模块最远检测距离。手册范围 10~100m，当前取 100m，让主控可以做 10~50m 远距离快速靠近预警。
 *
 * RADAR_MODULE_DIRECTION:
 *   0x00 只检测远离，0x01 只检测靠近，0x02 靠近/远离都检测。
 *   头盔项目只关心后方车辆靠近，所以默认 0x01。
 *
 * RADAR_MODULE_MIN_SPEED_KMH:
 *   模块内部最小检测速度。当前取 0km/h，尽量让模块输出原始目标，由主控做业务分级。
 *
 * RADAR_MODULE_NO_TARGET_DELAY_S:
 *   模块检测到靠近目标后的告警延时时间，范围 1~30s。
 *   当前取 1s，避免模块自身保持太久，主控再用会话逻辑防重复播报。
 */
#define RADAR_MODULE_MAX_DISTANCE_M      50U
#define RADAR_MODULE_DIRECTION           0x01U
#define RADAR_MODULE_MIN_SPEED_KMH       0U
#define RADAR_MODULE_NO_TARGET_DELAY_S   1U

/*
 * LD2451 模块内部灵敏度参数。
 *
 * RADAR_MODULE_TRIGGER_COUNT:
 *   模块内部连续有效触发次数，手册范围 1~10。
 *   当前取 2，保留一点硬件侧去抖。
 *
 * RADAR_MODULE_SNR_THRESHOLD:
 *   信噪比阈值。手册说明默认值为 4，值越低越灵敏，值越高越不易触发。
 *   当前取 4，贴近官方默认；如果误报明显，再考虑升到 6 或 8。
 */
#define RADAR_MODULE_TRIGGER_COUNT       2U
#define RADAR_MODULE_SNR_THRESHOLD       4U

/*
 * 主控报警保持时间。
 *
 * LD2451 有目标时约 100ms 输出一次，无目标时约 1s 输出一次。
 * 主控这里保持 1200ms，可以跨过个别丢帧/空闲帧，避免语音和灯条状态抖动。
 */
#define RADAR_ALARM_HOLD_MS          1200U

/*
 * 靠近速度触发阈值。
 *
 * LD2451 参考工程里 speed 字段单位是 km/h。
 * 0.5m/s = 1.8km/h；由于静止环境也可能抖到 1~2km/h，
 * 这里默认用 >= 3km/h，先把误报压住。
 */
#define RADAR_APPROACH_SPEED_MIN_KMH 3U

/*
 * 有效报警距离范围。
 *
 * 太近的 0m/1m 读数有时是雷达自身或近场杂波，太远的目标暂时也不需要蜂鸣。
 * 当前近距离报警上限为 10m：目标进入 10m 内后，触发原有 0x4A“车辆靠近”语音和双闪。
 * 如果你只想 5m 内报警，把 RADAR_TARGET_MAX_DISTANCE_M 改成 5U。
 */
#define RADAR_TARGET_MIN_DISTANCE_M  3U
#define RADAR_TARGET_MAX_DISTANCE_M  8U

/*
 * 远距离快速靠近播报距离范围。
 *
 * 10m 以内沿用原有“后方来车靠近”逻辑，并发送 0x4A。
 * 10m~50m 范围作为提前预警区；如果目标速度很快，则发送 0x6A。
 *
 * 判断时远距离快速靠近使用 distance_m > RADAR_FAST_TARGET_MIN_DISTANCE_M，
 * 因此 10m 边界不会同时触发 0x6A 和 0x4A。
 */
#define RADAR_FAST_TARGET_MIN_DISTANCE_M  RADAR_TARGET_MAX_DISTANCE_M
#define RADAR_FAST_TARGET_MAX_DISTANCE_M  50U

/*
 * 远距离快速靠近速度阈值，单位 km/h。
 *
 * speed_dir == 0x01 表示靠近；在此前提下，speed_kmh > 10 才认为是“车速快”。
 * 后续路测如果误报多，就调高；如果提醒太晚，就调低。
 */
#define RADAR_FAST_SPEED_MIN_KMH          16U

/*
 * 主控近距离报警确认帧数。
 *
 * LD2451 模块内部已经有“累计触发次数”和 SNR 阈值。
 * 主控不再重复做很重的连续帧确认，默认 1 帧即可把模块确认结果转成应用层状态。
 */
#define RADAR_APPROACH_CONFIRM_FRAMES 1U

/*
 * 主控远距离快速靠近确认帧数。
 *
 * 默认 1 帧，原因同 RADAR_APPROACH_CONFIRM_FRAMES。
 * 如果路测发现 10~50m 快速靠近误播，可以先把它调到 2。
 */
#define RADAR_FAST_CONFIRM_FRAMES         1U

#define LD2451_CMD_HEAD0             0xFDU
#define LD2451_CMD_HEAD1             0xFCU
#define LD2451_CMD_HEAD2             0xFBU
#define LD2451_CMD_HEAD3             0xFAU
#define LD2451_CMD_TAIL0             0x04U
#define LD2451_CMD_TAIL1             0x03U
#define LD2451_CMD_TAIL2             0x02U
#define LD2451_CMD_TAIL3             0x01U

#define LD2451_CMD_ENABLE_CONFIG     0x00FFU
#define LD2451_CMD_END_CONFIG        0x00FEU
#define LD2451_CMD_SET_DETECT_PARAM  0x0002U
#define LD2451_CMD_SET_SENSITIVITY   0x0003U

/* LD2451 ACK 帧里的命令字等于原命令字高字节置 0x01，例如 0x0002 的 ACK 为 0x0102。 */
#define LD2451_ACK_WORD_MASK         0x0100U

/* LD2451 ACK 状态：0 表示成功，1 表示失败。 */
#define LD2451_ACK_STATUS_OK         0x0000U

/* 雷达上报帧 payload[1]：0x01 表示模块内部判断存在靠近目标。 */
#define LD2451_ALARM_APPROACH        0x01U

/* LD2451 上报帧头：F4 F3 F2 F1。 */
#define LD2451_FRAME_HEAD0           0xF4U
#define LD2451_FRAME_HEAD1           0xF3U
#define LD2451_FRAME_HEAD2           0xF2U
#define LD2451_FRAME_HEAD3           0xF1U

/* LD2451 上报帧尾：F8 F7 F6 F5。 */
#define LD2451_FRAME_TAIL0           0xF8U
#define LD2451_FRAME_TAIL1           0xF7U
#define LD2451_FRAME_TAIL2           0xF6U
#define LD2451_FRAME_TAIL3           0xF5U

/*
 * 单次雷达数据解析结果。
 *
 * near_approach:
 *   10m 内普通靠近风险，对应原有 0x4A 语音和双闪逻辑。
 *
 * fast_approach:
 *   10m~50m 远距离高速靠近风险，对应新增 0x6A 语音预警。
 *
 * 两个标志分开保存，是为了让“远距离先提醒车速快，进入10m内再提醒车辆靠近”
 * 这两个播报可以按先后顺序独立触发。
 */
typedef struct {
  bool near_approach;
  bool fast_approach;
  bool alarm;
  bool target_valid;
  uint8_t target_count;
  uint8_t distance_m;
  uint8_t speed_dir;
  uint8_t speed_kmh;
  uint8_t snr;
} RadarParseResult;

/*
 * radar_huart 指向雷达使用的串口句柄。
 *
 * 当前 main.c 通常传入 &huart1。
 * 句柄本身由 CubeMX 生成，本模块只保存指针并使用 HAL UART API。
 */
static UART_HandleTypeDef *radar_huart = NULL;

/* DMA 直接把 USART1 收到的字节放进这个数组。 */
static uint8_t radar_rx_buffer[RADAR_RX_BUFFER_SIZE];

/*
 * rx_event_pending 表示 HAL 已经告诉我们“收到了一段雷达数据”。
 * 它在中断回调里置位，在主循环任务里清零。
 */
static volatile bool rx_event_pending = false;

/* rx_event_len 记录本次 DMA 实际收到多少字节。 */
static volatile uint16_t rx_event_len = 0U;

/*
 * approach_active 表示当前是否处于“有人靠近报警保持期”。
 *
 * true 时：
 *   - RadarService_IsApproachActive() 返回 true。
 *   - 应用层可据此触发语音或灯条双闪。
 */
static bool approach_active = false;

/*
 * fast_approach_active 表示当前处于“远距离快速靠近预警保持期”。
 *
 * true 时：
 *   - RadarService_IsFastApproachActive() 返回 true；
 *   - helmet_app.c 会向语音助手发送 0x6A。
 *
 * 它与 approach_active 独立：
 *   - fast_approach_active 负责 10m~50m 的提前语音预警；
 *   - approach_active 负责 10m 内的原有靠近提醒和双闪。
 */
static bool fast_approach_active = false;

/* alarm_until_ms 表示报警至少保持到哪个 HAL tick。 */
static uint32_t alarm_until_ms = 0U;

/* fast_alarm_until_ms 记录远距离快速靠近预警至少保持到哪个 HAL tick。 */
static uint32_t fast_alarm_until_ms = 0U;

/*
 * 连续满足靠近条件的帧数。
 *
 * 雷达单帧偶发误判较常见，因此不建议“一帧满足就报警”。
 * 当前连续 3 帧满足才进入 approach_active。
 */
static uint8_t approach_confirm_count = 0U;

/*
 * 远距离快速靠近连续确认帧数。
 *
 * 只有连续 RADAR_FAST_CONFIRM_FRAMES 帧都检测到 10m~50m 快速靠近，
 * 才会置位 fast_approach_active，避免单帧速度跳变导致误播。
 */
static uint8_t fast_approach_confirm_count = 0U;
/*
 * frame_count 记录成功解析到的合法上报帧数量。
 *
 * 这里包含无目标空帧。这样调试时可以区分：
 *   - frame_count 增加但没有报警：雷达串口链路正常，只是模块未认为有靠近目标；
 *   - frame_count 不增加：串口、供电、波特率、DMA 或模块状态存在问题。
 */
static uint32_t frame_count = 0U;
/*
 * debug_status 保存最近一次雷达解析结果和当前报警状态。
 *
 * 它只服务于串口调试，不参与核心报警判断。
 * 应用层通过 RadarService_GetDebugStatus() 读取它，并和 IMU/电池等状态合成一帧完整日志。
 */
static RadarDebugStatus debug_status = {0};
/*
 * 从小端字节数组中读 16 位无符号数。
 *
 * LD2451 命令帧、ACK 帧、上报帧的长度和命令字都使用小端格式。
 * 用这个小工具函数可以避免到处手写移位，降低字节序写错的概率。
 */
static uint16_t ReadLe16(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}
/*
 * 清理 USART 接收错误标志。
 *
 * 配置阶段尚未启动 DMA 接收，雷达模块可能已经输出过心跳帧。
 * 如果这些字节没有被及时读走，USART 可能产生 ORE 过载错误；
 * 不清掉错误标志时，后续阻塞接收 ACK 可能直接失败。
 */
static void ClearUartReceiveErrors(void)
{
  if (radar_huart == NULL)
  {
    return;
  }

  __HAL_UART_CLEAR_FLAG(radar_huart,
                        UART_CLEAR_OREF |
                        UART_CLEAR_NEF |
                        UART_CLEAR_PEF |
                        UART_CLEAR_FEF);
  radar_huart->ErrorCode = HAL_UART_ERROR_NONE;
}
/*
 * 向 LD2451 发送一条配置命令。
 *
 * 参数说明：
 *   cmd_word  : LD2451 命令字，例如 0x00FF 表示进入配置模式。
 *   cmd_value : 命令参数首地址，可以为 NULL。
 *   value_len : 命令参数长度，单位字节。
 *
 * 帧格式：
 *   FD FC FB FA | data_len_L data_len_H | cmd_L cmd_H | value... | 04 03 02 01
 *
 * 配置只在初始化时执行，命令也很短，所以这里用阻塞发送即可。
 * 当前 G474 工程的 USART1 只配置了 RX DMA，没有配置 TX DMA。
 */
static bool SendCommand(uint16_t cmd_word, const uint8_t *cmd_value, uint8_t value_len)
{
  uint8_t tx_buf[32];
  uint8_t idx = 0U;
  uint16_t data_len = (uint16_t)(2U + value_len);

  if (radar_huart == NULL || sizeof(tx_buf) < (uint32_t)(10U + value_len))
  {
    return false;
  }

  tx_buf[idx++] = LD2451_CMD_HEAD0;
  tx_buf[idx++] = LD2451_CMD_HEAD1;
  tx_buf[idx++] = LD2451_CMD_HEAD2;
  tx_buf[idx++] = LD2451_CMD_HEAD3;
  tx_buf[idx++] = (uint8_t)(data_len & 0xFFU);
  tx_buf[idx++] = (uint8_t)((data_len >> 8) & 0xFFU);
  tx_buf[idx++] = (uint8_t)(cmd_word & 0xFFU);
  tx_buf[idx++] = (uint8_t)((cmd_word >> 8) & 0xFFU);

  if (cmd_value != NULL && value_len > 0U)
  {
    memcpy(&tx_buf[idx], cmd_value, value_len);
    idx = (uint8_t)(idx + value_len);
  }

  tx_buf[idx++] = LD2451_CMD_TAIL0;
  tx_buf[idx++] = LD2451_CMD_TAIL1;
  tx_buf[idx++] = LD2451_CMD_TAIL2;
  tx_buf[idx++] = LD2451_CMD_TAIL3;

  return (HAL_UART_Transmit(radar_huart, tx_buf, idx, 100U) == HAL_OK);
}
/*
 * 在收到的一段字节流里查找指定命令的 ACK。
 *
 * 为什么要做“字节流查找”而不是固定位置读取：
 *   LD2451 在配置前后可能仍会上报 F4 F3 F2 F1 开头的数据帧；
 *   ACK 帧可能夹在普通上报帧之后；
 *   因此这里只寻找 FD FC FB FA 开头、命令字匹配、状态成功的 ACK 帧。
 *
 * 返回 true:
 *   找到对应命令的 ACK，且 ACK 状态为 0。
 *
 * 返回 false:
 *   没找到对应 ACK，或 ACK 状态非 0。
 */
static bool FindAckInBuffer(const uint8_t *buf, uint16_t len, uint16_t cmd_word)
{
  uint16_t expected_ack_word = (uint16_t)(cmd_word | LD2451_ACK_WORD_MASK);

  if (buf == NULL || len < 12U)
  {
    return false;
  }

  for (uint16_t pos = 0U; pos + 12U <= len; pos++)
  {
    uint16_t payload_len;
    uint16_t tail_pos;
    uint16_t ack_word;
    uint16_t ack_status;

    if (buf[pos + 0U] != LD2451_CMD_HEAD0 ||
        buf[pos + 1U] != LD2451_CMD_HEAD1 ||
        buf[pos + 2U] != LD2451_CMD_HEAD2 ||
        buf[pos + 3U] != LD2451_CMD_HEAD3)
    {
      continue;
    }

    payload_len = ReadLe16(&buf[pos + 4U]);
    tail_pos = (uint16_t)(pos + 6U + payload_len);
    if ((uint32_t)tail_pos + 4U > len || payload_len < 4U)
    {
      continue;
    }

    if (buf[tail_pos + 0U] != LD2451_CMD_TAIL0 ||
        buf[tail_pos + 1U] != LD2451_CMD_TAIL1 ||
        buf[tail_pos + 2U] != LD2451_CMD_TAIL2 ||
        buf[tail_pos + 3U] != LD2451_CMD_TAIL3)
    {
      continue;
    }

    ack_word = ReadLe16(&buf[pos + 6U]);
    ack_status = ReadLe16(&buf[pos + 8U]);

    if (ack_word == expected_ack_word)
    {
      return (ack_status == LD2451_ACK_STATUS_OK);
    }
  }

  return false;
}
/*
 * 发送一条配置命令并等待 ACK。
 *
 * 这是当前雷达配置链路的关键保护：
 *   以前代码只发送命令然后 HAL_Delay，无法知道雷达是否真的执行成功。
 *   现在每一步配置必须收到 ACK 成功才继续，失败则停止后续配置并进入只接收模式。
 */
static bool SendCommandAndWaitAck(uint16_t cmd_word,
                                  const uint8_t *cmd_value,
                                  uint8_t value_len)
{
  uint8_t rx_buf[96];
  uint16_t rx_len = 0U;
  uint32_t start_ms;
  HAL_StatusTypeDef rx_status;

  ClearUartReceiveErrors();
  if (!SendCommand(cmd_word, cmd_value, value_len))
  {
    return false;
  }

  start_ms = HAL_GetTick();
  while ((HAL_GetTick() - start_ms) < RADAR_ACK_TIMEOUT_MS)
  {
    uint8_t ch;

    rx_status = HAL_UART_Receive(radar_huart, &ch, 1U, 5U);
    if (rx_status == HAL_OK)
    {
      if (rx_len < sizeof(rx_buf))
      {
        rx_buf[rx_len++] = ch;
      }
      else
      {
        /*
         * 如果配置前雷达已经在持续上报普通数据帧，缓冲区可能被填满。
         * 这里保留最近的字节，继续等待 ACK 帧出现。
         */
        memmove(&rx_buf[0], &rx_buf[1], sizeof(rx_buf) - 1U);
        rx_buf[sizeof(rx_buf) - 1U] = ch;
      }

      if (FindAckInBuffer(rx_buf, rx_len, cmd_word))
      {
        return true;
      }
    }
    else if (rx_status == HAL_ERROR)
    {
      ClearUartReceiveErrors();
    }
  }

  return false;
}
/*
 * 按参考 radar 工程配置 LD2451。
 *
 * 当前配置含义：
 *   enable_value      : 进入配置模式；
 *   detect_value      : 模块内部检测距离、方向、最小速度和无目标延迟；
 *   sensitivity_value : 模块内部触发次数和 SNR 阈值。
 *
 * 注意：
 *   这里配置的是雷达模块内部上报策略，和主控自己的两级报警阈值不是一回事。
 *   每条命令都必须收到 ACK 成功才继续；任一步失败就停止配置，避免把模块留在不确定状态。
 */
static bool ConfigRadar(void)
{
  uint8_t enable_value[2] = {0x01U, 0x00U};
  uint8_t detect_value[4] = {
    RADAR_MODULE_MAX_DISTANCE_M,
    RADAR_MODULE_DIRECTION,
    RADAR_MODULE_MIN_SPEED_KMH,
    RADAR_MODULE_NO_TARGET_DELAY_S
  };
  uint8_t sensitivity_value[4] = {
    RADAR_MODULE_TRIGGER_COUNT,
    RADAR_MODULE_SNR_THRESHOLD,
    0x00U,
    0x00U
  };

  HAL_Delay(RADAR_POWER_ON_DELAY_MS);

  if (!SendCommandAndWaitAck(LD2451_CMD_ENABLE_CONFIG, enable_value, sizeof(enable_value)))
  {
    return false;
  }
  HAL_Delay(RADAR_CONFIG_GAP_MS);

  if (!SendCommandAndWaitAck(LD2451_CMD_SET_DETECT_PARAM, detect_value, sizeof(detect_value)))
  {
    (void)SendCommandAndWaitAck(LD2451_CMD_END_CONFIG, NULL, 0U);
    return false;
  }
  HAL_Delay(RADAR_CONFIG_GAP_MS);

  if (!SendCommandAndWaitAck(LD2451_CMD_SET_SENSITIVITY, sensitivity_value, sizeof(sensitivity_value)))
  {
    (void)SendCommandAndWaitAck(LD2451_CMD_END_CONFIG, NULL, 0U);
    return false;
  }
  HAL_Delay(RADAR_CONFIG_GAP_MS);

  if (!SendCommandAndWaitAck(LD2451_CMD_END_CONFIG, NULL, 0U))
  {
    return false;
  }
  HAL_Delay(RADAR_CONFIG_GAP_MS);

  return true;
}
/*
 * 启动一次“接收到空闲为止”的 DMA。
 *
 * HAL_UARTEx_ReceiveToIdle_DMA() 的含义：
 *   - DMA 持续收字节；
 *   - 当缓冲区满，或者串口出现 IDLE 空闲，HAL 会触发 RxEvent 回调；
 *   - 非常适合雷达这种“一帧一帧吐数据，但帧间有停顿”的设备。
 */
static void StartReceiveToIdleDma(void)
{
  if (radar_huart == NULL)
  {
    return;
  }

  if (HAL_UARTEx_ReceiveToIdle_DMA(radar_huart,
                                   radar_rx_buffer,
                                   sizeof(radar_rx_buffer)) != HAL_OK)
  {
    /*
     * 如果启动失败，先不在这里阻塞。
     * 后续 RadarService_Task() 或错误回调还会尝试重新启动。
     */
    return;
  }

  /*
   * 当前只关心“完整一段数据到来”，不需要 DMA 半满回调。
   * 关掉半传输中断可以少进一次中断，逻辑更清楚。
   */
  if (radar_huart->hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(radar_huart->hdmarx, DMA_IT_HT);
  }
}
/*
 * 在一段数据中查找并解析 LD2451 上报帧。
 *
 * 参数：
 *   buf : 一段 UART DMA 收到的数据。
 *   len : 该段数据有效长度。
 *
 * 参考工程的格式：
 *   帧头 4 字节：F4 F3 F2 F1
 *   长度 2 字节：小端，表示 payload 长度
 *   payload：
 *     payload[0] = 目标数量
 *     payload[1] = 报警字节
 *     后续每个目标 5 字节：
 *       angle_raw, distance_m, speed_dir, speed_kmh, snr
 *   帧尾 4 字节：F8 F7 F6 F5
 *
 * 返回值：
 *   near_approach:
 *     模块 alarm=1，且目标进入 10m 内，速度满足近距离提醒阈值。
 *
 *   fast_approach:
 *     模块 alarm=1，且目标位于 10~50m，速度超过远距离快速靠近阈值。
 *
 * 关键原则：
 *   LD2451 已经在模块内部完成“是否有靠近目标”的判断。
 *   主控优先使用 payload[1] 的 alarm 字段，不再把 speed_dir 作为靠近硬条件。
 *   speed_dir 仍然被正常解析，但当前只作为后续调试/校准依据。
 */
static RadarParseResult ParseApproachTarget(const uint8_t *buf, uint16_t len)
{
  RadarParseResult result = {0};
  uint16_t pos;

  if (buf == NULL || len < 10U)
  {
    return result;
  }

  for (pos = 0U; pos + 10U <= len; pos++)
  {
    uint16_t payload_len;
    uint16_t tail_pos;
    const uint8_t *payload;
    uint8_t target_num;
    uint8_t alarm;
    uint8_t i;

    if (buf[pos + 0U] != LD2451_FRAME_HEAD0 ||
        buf[pos + 1U] != LD2451_FRAME_HEAD1 ||
        buf[pos + 2U] != LD2451_FRAME_HEAD2 ||
        buf[pos + 3U] != LD2451_FRAME_HEAD3)
    {
      continue;
    }

    payload_len = ReadLe16(&buf[pos + 4U]);

    tail_pos = (uint16_t)(pos + 6U + payload_len);
    if ((uint32_t)tail_pos + 4U > len)
    {
      continue;
    }

    if (buf[tail_pos + 0U] != LD2451_FRAME_TAIL0 ||
        buf[tail_pos + 1U] != LD2451_FRAME_TAIL1 ||
        buf[tail_pos + 2U] != LD2451_FRAME_TAIL2 ||
        buf[tail_pos + 3U] != LD2451_FRAME_TAIL3)
    {
      continue;
    }

    frame_count++;
    result.target_count = 0U;
    result.alarm = false;
    result.target_valid = false;
    result.distance_m = 0U;
    result.speed_dir = 0U;
    result.speed_kmh = 0U;
    result.snr = 0U;

    if (payload_len < 2U)
    {
      /*
       * 手册说明：未检测到目标时，模块仍会输出帧头、长度、帧尾。
       * 这种空帧说明 UART 链路和模块基本存活，因此也计入 frame_count。
       */
      continue;
    }

    /*
     * payload 指向帧内有效载荷：
     *   payload[0] 是目标数量。
     *   payload[1] 是报警信息。0x01 表示模块内部判断存在靠近目标。
     *   payload[2] 开始是目标数组，每个目标 5 字节。
     */
    payload = &buf[pos + 6U];
    target_num = payload[0];
    alarm = payload[1];
    result.target_count = target_num;
    result.alarm = (alarm == LD2451_ALARM_APPROACH);

    /*
     * 从第三个 payload 字节开始，每 5 字节描述一个目标。
     * 为防止异常数据越界，循环条件同时检查 payload_len。
     */
    for (i = 0U; i < target_num && i < 10U; i++)
    {
      uint16_t offset = (uint16_t)(2U + (uint16_t)i * 5U);
      uint8_t distance_m;
      uint8_t speed_dir;
      uint8_t speed_kmh;
      uint8_t snr;

      if ((uint16_t)(offset + 4U) >= payload_len)
      {
        break;
      }

      distance_m = payload[offset + 1U];
      speed_dir = payload[offset + 2U];
      speed_kmh = payload[offset + 3U];
      snr = payload[offset + 4U];

      /*
       * 串口展示时优先展示“最近的目标”。
       * 如果一帧里有多个目标，最近目标通常最值得关注，也最便于调试近距离 0x4A 触发。
       */
      if (!result.target_valid || distance_m < result.distance_m)
      {
        result.target_valid = true;
        result.distance_m = distance_m;
        result.speed_dir = speed_dir;
        result.speed_kmh = speed_kmh;
        result.snr = snr;
      }

      /*
       * 近距离靠近：
       *   模块 alarm=1 已经表示“存在靠近目标”。
       *   主控这里只用距离和速度做二次业务过滤。
       */
      if (result.alarm &&
          distance_m >= RADAR_TARGET_MIN_DISTANCE_M &&
          distance_m <= RADAR_TARGET_MAX_DISTANCE_M &&
          speed_kmh >= RADAR_APPROACH_SPEED_MIN_KMH)
      {
        result.near_approach = true;
      }

      /*
       * 远距离快速靠近：
       *   10m~50m 内，方向为靠近，速度大于 18km/h。
       *   这是新增的提前预警逻辑，对应 0x6A 语音。
       *
       * 注意这里使用 distance_m > RADAR_FAST_TARGET_MIN_DISTANCE_M，
       * 因此目标进入 10m 内后，不再继续触发 0x6A，而是切换到近距离 0x4A。
       */
      if (result.alarm &&
          distance_m > RADAR_FAST_TARGET_MIN_DISTANCE_M &&
          distance_m <= RADAR_FAST_TARGET_MAX_DISTANCE_M &&
          speed_kmh > RADAR_FAST_SPEED_MIN_KMH)
      {
        result.fast_approach = true;
      }
    }
  }

  return result;
}
void RadarService_Init(UART_HandleTypeDef *huart)
{
  /*
   * 初始化所有运行状态。
   * 注意这里不假设 huart 一定非空；如果传 NULL，后续发送/接收函数会直接返回。
   */
  radar_huart = huart;
  rx_event_pending = false;
  rx_event_len = 0U;
  approach_active = false;
  fast_approach_active = false;
  alarm_until_ms = 0U;
  fast_alarm_until_ms = 0U;
  approach_confirm_count = 0U;
  fast_approach_confirm_count = 0U;
  frame_count = 0U;
  memset(&debug_status, 0, sizeof(debug_status));

#if (RADAR_CONFIG_ON_STARTUP != 0U)
  (void)ConfigRadar();
#endif
  StartReceiveToIdleDma();
}
void RadarService_Task(void)
{
  uint16_t len = 0U;
  uint32_t now_ms = HAL_GetTick();
  RadarParseResult parse_result = {0};

  if (rx_event_pending)
  {
    /*
     * 取走接收事件。
     * rx_event_pending/rx_event_len 会在 UART 回调中被修改，
     * 所以这里用短临界区保护。
     */
    __disable_irq();
    len = rx_event_len;
    rx_event_len = 0U;
    rx_event_pending = false;
    __enable_irq();

    parse_result = ParseApproachTarget(radar_rx_buffer, len);
    debug_status.last_rx_len = len;
    debug_status.frame_count = frame_count;
    debug_status.target_count = parse_result.target_count;
    debug_status.alarm = parse_result.alarm;
    debug_status.target_valid = parse_result.target_valid;
    debug_status.distance_m = parse_result.distance_m;
    debug_status.speed_dir = parse_result.speed_dir;
    debug_status.speed_kmh = parse_result.speed_kmh;
    debug_status.snr = parse_result.snr;
    debug_status.near_approach = parse_result.near_approach;
    debug_status.fast_approach = parse_result.fast_approach;

    if (parse_result.near_approach)
    {
      if (approach_confirm_count < RADAR_APPROACH_CONFIRM_FRAMES)
      {
        approach_confirm_count++;
      }

      if (approach_confirm_count >= RADAR_APPROACH_CONFIRM_FRAMES)
      {
        approach_active = true;
        alarm_until_ms = now_ms + RADAR_ALARM_HOLD_MS;
      }
    }
    else
    {
      approach_confirm_count = 0U;
    }

    if (parse_result.fast_approach)
    {
      if (fast_approach_confirm_count < RADAR_FAST_CONFIRM_FRAMES)
      {
        fast_approach_confirm_count++;
      }

      if (fast_approach_confirm_count >= RADAR_FAST_CONFIRM_FRAMES)
      {
        fast_approach_active = true;
        fast_alarm_until_ms = now_ms + RADAR_ALARM_HOLD_MS;
      }
    }
    else
    {
      fast_approach_confirm_count = 0U;
    }

    /*
     * ReceiveToIdle DMA 是一次性接收。
     * 每处理完一段数据，都必须重新启动下一次接收。
     */
    StartReceiveToIdleDma();
  }

  if (approach_active && (int32_t)(now_ms - alarm_until_ms) >= 0)
  {
    approach_active = false;
  }

  if (fast_approach_active && (int32_t)(now_ms - fast_alarm_until_ms) >= 0)
  {
    fast_approach_active = false;
  }

  debug_status.frame_count = frame_count;
  debug_status.approach_active = approach_active;
  debug_status.fast_approach_active = fast_approach_active;
  debug_status.approach_confirm_count = approach_confirm_count;
  debug_status.fast_confirm_count = fast_approach_confirm_count;
}
void RadarService_OnUartError(UART_HandleTypeDef *huart)
{
  if (huart != radar_huart)
  {
    return;
  }

  /*
   * 串口错误后重新启动 DMA 接收。
   * HAL 底层会在错误回调前处理多数错误标志，这里只负责恢复业务接收链路。
   */
  StartReceiveToIdleDma();
}
/*
 * 查询当前是否处于靠近报警状态。
 *
 * 返回 true 表示：
 *   近期连续多帧检测到目标靠近，并且报警保持时间尚未结束。
 */
bool RadarService_IsApproachActive(void)
{
  return approach_active;
}
/*
 * 查询远距离快速靠近预警状态。
 *
 * 只要 fast_approach_active 仍在保持期内，就返回 true。
 * 应用层用它触发 0x6A 语音；灯光双闪仍由 10m 内的 approach_active 控制。
 */
bool RadarService_IsFastApproachActive(void)
{
  return fast_approach_active;
}
/*
 * 获取成功解析到的 LD2451 合法上报帧数量。
 *
 * 用途：
 *   调试串口或上位机可用它判断“雷达串口是否真的在持续收帧”。
 *   该计数包含无目标空帧，不只统计有目标帧。
 */
uint32_t RadarService_GetFrameCount(void)
{
  return frame_count;
}
/*
 * 获取雷达调试快照。
 *
 * 这里只做结构体拷贝，不重新解析串口数据。
 * 这样应用层统一打印时不会影响雷达接收 DMA，也不会改变报警状态。
 */
bool RadarService_GetDebugStatus(RadarDebugStatus *status)
{
  if (status == NULL)
  {
    return false;
  }

  *status = debug_status;
  return true;
}
/*
 * HAL 的接收到空闲回调。
 *
 * 注意：
 *   这个回调会被所有启用了 ReceiveToIdle 的串口共享。
 *   所以必须先判断 huart 是否是雷达串口。
 */
void RadarService_OnRxEvent(UART_HandleTypeDef *huart, uint16_t size)
{
  if (huart != radar_huart)
  {
    return;
  }

  if (size > sizeof(radar_rx_buffer))
  {
    size = sizeof(radar_rx_buffer);
  }

  rx_event_len = size;
  rx_event_pending = true;
}
