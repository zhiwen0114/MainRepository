/*
 * 文件名：bsp_lsm6dso.c
 *
 * 文件定位：
 *   LSM6DSO 的板级支持包，也就是 BSP 层。
 *
 * 这个文件只做一件事：
 * 把 STM32 HAL 的 I2C 读写封装成 LSM6DSO 的基础驱动层。
 *
 * 业务层不需要知道寄存器地址怎么拆，也不需要知道 raw bytes 怎么拼成 int16_t，
 * 只调用本文件提供的几个高层接口即可。
 *
 * 分层边界：
 *   - 本文件负责：I2C 寄存器读写、WHO_AM_I 检查、量程设置、原始值换算、free-fall 配置。
 *   - 本文件不负责：转向灯、跌倒状态机、姿态不正逻辑、串口打印策略。
 *
 * LSM6DSO I2C 注意事项：
 *   STM32 HAL 使用 8bit I2C 地址格式，所以 7bit 地址 0x6A 要左移一位写成 (0x6A << 1)。
 *   如果 SA0/SDO 引脚接高电平，7bit 地址会变为 0x6B。
 */

#include "bsp_lsm6dso.h"

#define LSM6DSO_I2C_ADDR             (0x6A << 1)  /* SA0=GND；若 SA0=VDD，则改成 (0x6B << 1)。 */

/* CTRL3_C：通用控制寄存器，常用来开启 BDU 和寄存器地址自增。 */
#define LSM6DSO_REG_CTRL3_C          0x12

/* CTRL1_XL：加速度计控制寄存器，配置 ODR、量程、滤波等。 */
#define LSM6DSO_REG_CTRL1_XL         0x10

/* CTRL2_G：陀螺仪控制寄存器，配置 ODR、量程等。 */
#define LSM6DSO_REG_CTRL2_G          0x11

/* ALL_INT_SRC：总中断源寄存器，用来轮询 free-fall 等事件标志。 */
#define LSM6DSO_REG_ALL_INT_SRC      0x1A

/* OUT_TEMP_L：温度输出低字节。LSM6DSO 数据寄存器从这里开始连续排列。 */
#define LSM6DSO_REG_OUT_TEMP_L       0x20

/* WHO_AM_I：芯片 ID 寄存器，正常 LSM6DSO 返回 0x6C。 */
#define LSM6DSO_REG_WHO_AM_I         0x0F

/* TAP_CFG0：点击/6D/中断相关配置，这里使用其中的 lir 锁存位。 */
#define LSM6DSO_REG_TAP_CFG0         0x56

/* TAP_CFG2：嵌入式功能中断总使能位所在寄存器。 */
#define LSM6DSO_REG_TAP_CFG2         0x58

/* WAKE_UP_DUR：唤醒/自由落体持续时间相关配置，高位持续时间在这里。 */
#define LSM6DSO_REG_WAKE_UP_DUR      0x5C

/* FREE_FALL：free-fall 阈值和持续时间低位配置寄存器。 */
#define LSM6DSO_REG_FREE_FALL        0x5D

/* MD2_CFG：把内部事件路由到 INT2 引脚的配置寄存器。 */
#define LSM6DSO_REG_MD2_CFG          0x5F

/* LSM6DSO 固定 WHO_AM_I ID。读不到 0x6C 时，通常是接线、地址或 I2C 配置问题。 */
#define LSM6DSO_WHO_AM_I_VALUE       0x6C

/*
 * 加速度灵敏度系数。
 *
 * 当前 CTRL1_XL 配置为 +/-4g 量程。
 * 数据手册给出的灵敏度约为 0.122 mg/LSB。
 * 换算成 g/LSB：
 *   0.122 mg = 0.000122 g
 */
#define ACC_SCALE_G_PER_LSB          0.000122f

/*
 * 陀螺仪灵敏度系数。
 *
 * 当前 CTRL2_G 配置为 +/-500 dps 量程。
 * 数据手册给出的灵敏度约为 17.5 mdps/LSB。
 * 换算成 dps/LSB：
 *   17.5 mdps = 0.0175 dps
 */
#define GYRO_SCALE_DPS_PER_LSB       0.0175f

/*
 * 保存当前 I2C 句柄，后续所有读写都复用它。
 *
 * 这个句柄由 CubeMX 在 i2c.c 中初始化，例如 hi2c1。
 * LSM6DSO_Init() 调用后，本文件内部函数就可以通过 lsm6dso_i2c 访问总线。
 */
static I2C_HandleTypeDef *lsm6dso_i2c = NULL;

/*
 * 把两个字节拼成有符号 16 位数。
 *
 * LSM6DSO 输出数据是小端格式：
 *   low  : 低 8 位
 *   high : 高 8 位
 *
 * 返回值：
 *   int16_t 原始码值，后续再乘灵敏度系数转换成物理单位。
 */
static int16_t MakeInt16(uint8_t low, uint8_t high)
{
  return (int16_t)((uint16_t)high << 8 | low);
}

/*
 * 写一个 LSM6DSO 寄存器。
 *
 * 参数说明：
 *   reg   : LSM6DSO 内部寄存器地址，例如 0x10。
 *   value : 要写入该寄存器的 8bit 值。
 *
 * HAL_I2C_Mem_Write 参数解释：
 *   lsm6dso_i2c          : I2C 外设句柄。
 *   LSM6DSO_I2C_ADDR     : 8bit 器件地址。
 *   reg                  : 从机内部寄存器地址。
 *   I2C_MEMADD_SIZE_8BIT : LSM6DSO 寄存器地址宽度是 8 位。
 *   &value, 1            : 发送 1 个字节数据。
 *   100                  : 超时时间 100ms。
 */
static HAL_StatusTypeDef WriteReg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(lsm6dso_i2c, LSM6DSO_I2C_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1, 100);
}

/*
 * 读一个 LSM6DSO 寄存器。
 *
 * value 是输出参数，函数成功后 *value 保存读到的寄存器值。
 */
static HAL_StatusTypeDef ReadReg(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(lsm6dso_i2c, LSM6DSO_I2C_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, value, 1, 100);
}

/*
 * 初始化 LSM6DSO。
 *
 * 参数说明：
 *   hi2c     : CubeMX 初始化好的 I2C 句柄。
 *   who_am_i : 输出参数，可传 NULL；非 NULL 时返回读到的芯片 ID。
 *
 * 初始化步骤：
 *   1. 保存 I2C 句柄。
 *   2. 读取 WHO_AM_I，确认通信正常且芯片型号正确。
 *   3. 配置 CTRL3_C，打开 BDU 和地址自增。
 *   4. 配置加速度计 ODR/量程。
 *   5. 配置陀螺仪 ODR/量程。
 *
 * 返回值：
 *   true  : 初始化成功。
 *   false : I2C 通信失败、ID 错误或寄存器配置失败。
 */
bool LSM6DSO_Init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i)
{
  uint8_t id = 0;

  lsm6dso_i2c = hi2c;

  /* 先读 WHO_AM_I，确认总线通、器件在、地址对。 */
  if (ReadReg(LSM6DSO_REG_WHO_AM_I, &id) != HAL_OK)
  {
    return false;
  }

  if (who_am_i != NULL)
  {
    *who_am_i = id;
  }

  if (id != LSM6DSO_WHO_AM_I_VALUE)
  {
    return false;
  }

  /*
   * CTRL3_C:
   *   BDU=1   -> 防止高低字节跨采样撕裂
   *   IF_INC=1 -> 允许连续读多个寄存器
   */
  if (WriteReg(LSM6DSO_REG_CTRL3_C, 0x44) != HAL_OK)
  {
    return false;
  }

  /*
   * CTRL1_XL = 0x5A:
   *   ODR_XL[3:0] = 0101 -> 208Hz
   *   FS_XL[1:0]  = 10   -> +/-4g
   *
 *   头盔场景下，这个频率足够跟踪动作，又不会太吵。
   */
  if (WriteReg(LSM6DSO_REG_CTRL1_XL, 0x5A) != HAL_OK)
  {
    return false;
  }

  /*
   * CTRL2_G = 0x54:
   *   ODR_G[3:0] = 0101 -> 208Hz
   *   FS_G[1:0]  = 01   -> +/-500dps
   *
 *   你当前的转头/跌倒判断都还会用到角速度，因此 gyro 不能关。
   */
  if (WriteReg(LSM6DSO_REG_CTRL2_G, 0x54) != HAL_OK)
  {
    return false;
  }

  HAL_Delay(20);
  return true;
}

/*
 * 配置 LSM6DSO 硬件 free-fall 检测。
 *
 * 目标效果：
 *   当 LSM6DSO 内部判断出现自由落体/失重事件时，
 *   通过 INT2 引脚输出中断信号给 STM32 的 EXTI。
 *
 * 关键配置链路：
 *   1. TAP_CFG0.lir = 1
 *      中断锁存，避免很窄的脉冲被 MCU 漏掉。
 *
 *   2. WAKE_UP_DUR + FREE_FALL
 *      设置 free-fall 阈值和持续时间。
 *
 *   3. MD2_CFG.int2_ff = 1
 *      把 free-fall 事件路由到 INT2。
 *
 *   4. TAP_CFG2.interrupts_enable = 1
 *      嵌入式功能中断总开关。这个位遗漏时，经常出现“寄存器有标志但引脚不出中断”。
 */
bool LSM6DSO_ConfigFreeFall(void)
{
  uint8_t reg;

  if (lsm6dso_i2c == NULL)
  {
    return false;
  }

  /*
   * TAP_CFG0.lir = 1
   * 让中断保持锁存，避免 MCU 来不及响应时脉冲被错过。
   */
  if (ReadReg(LSM6DSO_REG_TAP_CFG0, &reg) != HAL_OK)
  {
    return false;
  }
  reg |= 0x01U;
  if (WriteReg(LSM6DSO_REG_TAP_CFG0, reg) != HAL_OK)
  {
    return false;
  }

  /*
   * WAKE_UP_DUR[7] = free-fall duration MSB
   * FREE_FALL[7:3]  = free-fall duration LSB + threshold
   *
   * 这里先用较容易验证的一组参数：
   *   - 持续时间更短
   *   - 阈值更高一些
   * 这样你在做台面/软垫自由下落实验时更容易看到中断。
   */
  if (ReadReg(LSM6DSO_REG_WAKE_UP_DUR, &reg) != HAL_OK)
  {
    return false;
  }
  reg &= (uint8_t)~0x80U;
  if (WriteReg(LSM6DSO_REG_WAKE_UP_DUR, reg) != HAL_OK)
  {
    return false;
  }

  /*
   * FREE_FALL 寄存器写入值说明：
   *   (3U << 3) : FF_DUR 低位，表示自由落体持续时间的一部分。
   *   7U        : FF_THS 阈值编码，数值越大，失重判定阈值越高。
   *
   * 这一组参数偏向“容易触发”，用于当前验证阶段。
   * 后续若颠簸误触发多，应收紧持续时间和阈值，并结合撞击窗口判断。
   */
  reg = (uint8_t)((3U << 3) | 7U);
  if (WriteReg(LSM6DSO_REG_FREE_FALL, reg) != HAL_OK)
  {
    return false;
  }

  /*
   * MD2_CFG.int2_ff = 1
   * 把 free-fall 事件路由到 INT2 引脚。
   */
  if (ReadReg(LSM6DSO_REG_MD2_CFG, &reg) != HAL_OK)
  {
    return false;
  }
  reg |= 0x10U;
  if (WriteReg(LSM6DSO_REG_MD2_CFG, reg) != HAL_OK)
  {
    return false;
  }

  /*
   * TAP_CFG2.interrupts_enable = 1
   * 这是官方驱动里非常容易忽略的“总开关”。
   * 没有它，中断标志可能已经有了，但引脚不一定输出。
   */
  if (ReadReg(LSM6DSO_REG_TAP_CFG2, &reg) != HAL_OK)
  {
    return false;
  }
  reg |= 0x80U;
  if (WriteReg(LSM6DSO_REG_TAP_CFG2, reg) != HAL_OK)
  {
    return false;
  }

  return true;
}

/*
 * 读取 free-fall 标志。
 *
 * 参数说明：
 *   flag : 输出参数。true 表示 ALL_INT_SRC.ff_ia 当前为 1。
 *
 * 为什么既用 EXTI 又轮询这个标志：
 *   - EXTI 是主要路径，响应快。
 *   - 轮询是兜底路径，可以发现中断线接错、极性错误、NVIC 未开等问题。
 */
bool LSM6DSO_ReadFreeFallFlag(bool *flag)
{
  uint8_t reg;

  if (flag == NULL || lsm6dso_i2c == NULL)
  {
    return false;
  }

  /* ALL_INT_SRC.ff_ia = 1 表示当前检测到了 free-fall 事件。 */
  if (ReadReg(LSM6DSO_REG_ALL_INT_SRC, &reg) != HAL_OK)
  {
    return false;
  }

  *flag = ((reg & 0x01U) != 0U);
  return true;
}

/*
 * 读取一帧 LSM6DSO 数据。
 *
 * 参数说明：
 *   sample : 输出参数。函数成功后写入加速度、陀螺仪和温度。
 *
 * 数据读取方式：
 *   从 OUT_TEMP_L 开始连续读取 14 字节：
 *     0~1   : 温度
 *     2~7   : 陀螺仪 X/Y/Z
 *     8~13  : 加速度 X/Y/Z
 *
 * 为什么可以连续读：
 *   LSM6DSO_Init() 中已经设置 CTRL3_C.IF_INC=1，
 *   所以读完一个寄存器后，芯片内部地址会自动加 1。
 */
bool LSM6DSO_ReadSample(Lsm6dsoSample *sample)
{
  uint8_t raw[14];
  AxisRaw acc_raw;
  AxisRaw gyro_raw;
  int16_t temp_raw;

  if (sample == NULL || lsm6dso_i2c == NULL)
  {
    return false;
  }

  /*
   * 从 OUT_TEMP_L 开始连续读 14 字节：
   *   temp(2) + gyro(6) + acc(6)
   * 这是官方推荐的批量读取方式，配合 IF_INC 最省事。
   */
  if (HAL_I2C_Mem_Read(lsm6dso_i2c, LSM6DSO_I2C_ADDR, LSM6DSO_REG_OUT_TEMP_L,
                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw), 100) != HAL_OK)
  {
    return false;
  }

  temp_raw = MakeInt16(raw[0], raw[1]);
  gyro_raw.x = MakeInt16(raw[2], raw[3]);
  gyro_raw.y = MakeInt16(raw[4], raw[5]);
  gyro_raw.z = MakeInt16(raw[6], raw[7]);
  acc_raw.x = MakeInt16(raw[8], raw[9]);
  acc_raw.y = MakeInt16(raw[10], raw[11]);
  acc_raw.z = MakeInt16(raw[12], raw[13]);

  sample->acc_g.x = acc_raw.x * ACC_SCALE_G_PER_LSB;
  sample->acc_g.y = acc_raw.y * ACC_SCALE_G_PER_LSB;
  sample->acc_g.z = acc_raw.z * ACC_SCALE_G_PER_LSB;

  sample->gyro_dps.x = gyro_raw.x * GYRO_SCALE_DPS_PER_LSB;
  sample->gyro_dps.y = gyro_raw.y * GYRO_SCALE_DPS_PER_LSB;
  sample->gyro_dps.z = gyro_raw.z * GYRO_SCALE_DPS_PER_LSB;

  /*
   * 温度换算：
   *   LSM6DSO 温度输出通常按 256 LSB/℃，25℃ 为基准。
   *   这个温度主要用于观察芯片工作状态，不参与当前头盔业务判断。
   */
  sample->temp_c = (temp_raw / 256.0f) + 25.0f;
  return true;
}
