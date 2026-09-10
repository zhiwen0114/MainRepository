#include "bsp_lsm6dso.h"

/*
 * 这个文件只做一件事：
 * 把 STM32 HAL 的 I2C 读写封装成 LSM6DSO 的基础驱动层。
 *
 * 业务层不需要知道寄存器地址怎么拆，也不需要知道 raw bytes 怎么拼成 int16_t，
 * 只调用本文件提供的几个高层接口即可。
 */

#define LSM6DSO_I2C_ADDR             (0x6A << 1)  /* SA0=GND；若 SA0=VDD，则改成 (0x6B << 1)。 */
#define LSM6DSO_REG_FIFO_CTRL1       0x07
#define LSM6DSO_REG_FIFO_CTRL2       0x08
#define LSM6DSO_REG_FIFO_CTRL3       0x09
#define LSM6DSO_REG_FIFO_CTRL4       0x0A
#define LSM6DSO_REG_CTRL3_C          0x12
#define LSM6DSO_REG_CTRL1_XL         0x10
#define LSM6DSO_REG_CTRL2_G          0x11
#define LSM6DSO_REG_CTRL8_XL         0x17
#define LSM6DSO_REG_ALL_INT_SRC      0x1A
#define LSM6DSO_REG_D6D_SRC          0x1D
#define LSM6DSO_REG_OUT_TEMP_L       0x20
#define LSM6DSO_REG_FIFO_STATUS1     0x3A
#define LSM6DSO_REG_FIFO_DATA_TAG    0x78
#define LSM6DSO_REG_FIFO_DATA_X_L    0x79
#define LSM6DSO_REG_WHO_AM_I         0x0F
#define LSM6DSO_REG_TAP_CFG0         0x56
#define LSM6DSO_REG_TAP_CFG2         0x58
#define LSM6DSO_REG_TAP_THS_6D       0x59
#define LSM6DSO_REG_WAKE_UP_DUR      0x5C
#define LSM6DSO_REG_FREE_FALL        0x5D
#define LSM6DSO_REG_MD1_CFG          0x5E
#define LSM6DSO_REG_MD2_CFG          0x5F

#define LSM6DSO_WHO_AM_I_VALUE       0x6C

/*
 * FIFO 固定参数，数值与 ST 官方 lsm6dso_reg.h 枚举保持一致。
 *
 * BDR_XL=5:
 *   以208Hz把加速度样本写入FIFO。
 *
 * FIFO_MODE=6:
 *   Stream模式。FIFO满后覆盖最旧记录，适合持续运行的头盔。
 *
 * XL_NC_TAG=2:
 *   FIFO TAG 中的普通未压缩加速度样本标识。
 */
#define LSM6DSO_FIFO_WATERMARK_RECORDS  8U
#define LSM6DSO_FIFO_BDR_XL_208HZ       5U
#define LSM6DSO_FIFO_STREAM_MODE        6U
#define LSM6DSO_FIFO_XL_NC_TAG          2U
#define LSM6DSO_FIFO_TAG_SHIFT          3U
#define LSM6DSO_FIFO_LEVEL_HIGH_MASK    0x03U
#define LSM6DSO_FIFO_OVERRUN_MASK       0x40U

/*
 * I2C 单次访问超时时间。
 *
 * 原来使用 100ms，问题是：一旦 I2C 总线异常，主循环会被每次读写长期卡住，
 * 进而造成蓝牙、雷达、灯条和姿态状态全部表现出“高延时”。
 *
 * 这里改成短超时。真正连续失败时，由 helmet_app.c 做总线恢复和芯片重新初始化。
 */
#define LSM6DSO_I2C_TIMEOUT_MS       10U

/* 量程和灵敏度系数：
 * +/-4g 时，加速度每个 LSB 约等于 0.122mg
 * +/-500 dps 时，陀螺仪每个 LSB 约等于 17.5mdps
 */
#define ACC_SCALE_G_PER_LSB          0.000122f
#define GYRO_SCALE_DPS_PER_LSB       0.0175f

/* 保存当前 I2C 句柄，后续所有读写都复用它。 */
static I2C_HandleTypeDef *lsm6dso_i2c = NULL;

/* 把两个字节拼成有符号 16 位数：低字节在前，高字节在后。 */
static int16_t MakeInt16(uint8_t low, uint8_t high)
{
  return (int16_t)((uint16_t)high << 8 | low);
}

/* 写一个寄存器。HAL_I2C_Mem_Write 是 STM32 HAL 的标准“寄存器写”接口。 */
static HAL_StatusTypeDef WriteReg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(lsm6dso_i2c, LSM6DSO_I2C_ADDR, reg,
                           I2C_MEMADD_SIZE_8BIT, &value, 1, LSM6DSO_I2C_TIMEOUT_MS);
}

/* 读一个寄存器。 */
static HAL_StatusTypeDef ReadReg(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(lsm6dso_i2c, LSM6DSO_I2C_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, value, 1, LSM6DSO_I2C_TIMEOUT_MS);
}

/* 连续读取多个寄存器，FIFO状态和三轴数据读取会复用这个接口。 */
static HAL_StatusTypeDef ReadRegs(uint8_t reg, uint8_t *data, uint16_t len)
{
  return HAL_I2C_Mem_Read(lsm6dso_i2c, LSM6DSO_I2C_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, data, len, LSM6DSO_I2C_TIMEOUT_MS);
}

bool LSM6DSO_Init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i)
{
  uint8_t id = 0;
  lsm6dso_i2c = hi2c;

  /* 先读 WHO_AM_I，确认总线通、器件在、地址对。 */
  if (ReadReg(LSM6DSO_REG_WHO_AM_I, &id) != HAL_OK){return false;}
  if (who_am_i != NULL){*who_am_i = id;}
  if (id != LSM6DSO_WHO_AM_I_VALUE){return false;}
  /*
   * CTRL3_C:
   *   BDU=1   -> 防止高低字节跨采样撕裂
   *   IF_INC=1 -> 允许连续读多个寄存器
   */
  if (WriteReg(LSM6DSO_REG_CTRL3_C, 0x44) != HAL_OK){return false;}
  /*
   * CTRL1_XL:
   *   这里把加速度计设为 208Hz、+/-4g。
   *   头盔场景下，这个频率足够跟踪动作，又不会太吵。
   */
  if (WriteReg(LSM6DSO_REG_CTRL1_XL, 0x5A) != HAL_OK){return false;}
  /*
   * CTRL2_G:
   *   这里把陀螺仪设为 208Hz、+/-500dps。
   *   你当前的转头/跌倒判断都还会用到角速度，因此 gyro 不能关。
   */
  if (WriteReg(LSM6DSO_REG_CTRL2_G, 0x54) != HAL_OK){return false;}
  HAL_Delay(20);
  return true;
}

bool LSM6DSO_ConfigAccelFifo(void)
{
  uint8_t reg;

  if (lsm6dso_i2c == NULL)
  {
    return false;
  }

  /*
   * 配置前先切到 BYPASS。
   * 这样会清空旧FIFO内容，避免I2C恢复或重新初始化后读到故障前的历史样本。
   */
  if (ReadReg(LSM6DSO_REG_FIFO_CTRL4, &reg) != HAL_OK)
  {
    return false;
  }
  reg &= (uint8_t)~0x07U;
  if (WriteReg(LSM6DSO_REG_FIFO_CTRL4, reg) != HAL_OK)
  {
    return false;
  }

  /* Watermark低8位；当前值为8，因此FIFO_CTRL2中的第9位固定为0。 */
  if (WriteReg(LSM6DSO_REG_FIFO_CTRL1,
               (uint8_t)LSM6DSO_FIFO_WATERMARK_RECORDS) != HAL_OK)
  {
    return false;
  }

  /*
   * FIFO_CTRL2：
   *   WTM[8]=0、压缩关闭、STOP_ON_WTM=0。
   * 当前不用watermark中断，只把它保留为可观察的FIFO水位参考。
   */
  if (WriteReg(LSM6DSO_REG_FIFO_CTRL2, 0x00U) != HAL_OK)
  {
    return false;
  }

  /*
   * FIFO_CTRL3低4位是BDR_XL，高4位是BDR_GY。
   * 这里只批处理208Hz加速度，不把陀螺仪放入FIFO，减少I2C和FIFO负担。
   */
  if (WriteReg(LSM6DSO_REG_FIFO_CTRL3,
               (uint8_t)LSM6DSO_FIFO_BDR_XL_208HZ) != HAL_OK)
  {
    return false;
  }

  /* 禁止温度/时间戳批处理，并将FIFO切换到Stream模式。 */
  if (WriteReg(LSM6DSO_REG_FIFO_CTRL4,
               (uint8_t)LSM6DSO_FIFO_STREAM_MODE) != HAL_OK)
  {
    return false;
  }

  return true;
}

bool LSM6DSO_ReadAccelFifo(AxisFloat *samples,
                           uint16_t capacity,
                           uint16_t *sample_count,
                           Lsm6dsoFifoReadInfo *info)
{
  uint8_t status[2];
  uint16_t fifo_level;
  uint16_t records_to_drain;
  uint16_t records_drained = 0U;
  uint16_t acceleration_samples = 0U;

  if (samples == NULL || capacity == 0U || sample_count == NULL ||
      lsm6dso_i2c == NULL)
  {
    return false;
  }

  *sample_count = 0U;

  if (info != NULL)
  {
    info->unread_records = 0U;
    info->records_drained = 0U;
    info->acceleration_samples = 0U;
    info->overrun = false;
  }

  /*
   * FIFO_STATUS1 + FIFO_STATUS2：
   *   STATUS1保存未读记录数低8位；
   *   STATUS2 bit1:0保存高2位，bit6表示FIFO溢出。
   */
  if (ReadRegs(LSM6DSO_REG_FIFO_STATUS1, status, sizeof(status)) != HAL_OK)
  {
    return false;
  }

  fifo_level = (uint16_t)status[0] |
               ((uint16_t)(status[1] & LSM6DSO_FIFO_LEVEL_HIGH_MASK) << 8);
  records_to_drain = (fifo_level < capacity) ? fifo_level : capacity;

  while (records_drained < records_to_drain)
  {
    uint8_t tag_raw;
    uint8_t raw[6];
    uint8_t sensor_tag;

    /*
     * 按ST官方例程顺序先读TAG，再读同一条记录的6字节数据。
     * 读完Z_H后FIFO自动前移到下一条记录。
     */
    if (ReadReg(LSM6DSO_REG_FIFO_DATA_TAG, &tag_raw) != HAL_OK ||
        ReadRegs(LSM6DSO_REG_FIFO_DATA_X_L, raw, sizeof(raw)) != HAL_OK)
    {
      return false;
    }

    records_drained++;
    sensor_tag = (uint8_t)(tag_raw >> LSM6DSO_FIFO_TAG_SHIFT);

    if (sensor_tag == LSM6DSO_FIFO_XL_NC_TAG)
    {
      samples[acceleration_samples].x =
          MakeInt16(raw[0], raw[1]) * ACC_SCALE_G_PER_LSB;
      samples[acceleration_samples].y =
          MakeInt16(raw[2], raw[3]) * ACC_SCALE_G_PER_LSB;
      samples[acceleration_samples].z =
          MakeInt16(raw[4], raw[5]) * ACC_SCALE_G_PER_LSB;
      acceleration_samples++;
    }
  }

  *sample_count = acceleration_samples;

  if (info != NULL)
  {
    info->unread_records = fifo_level;
    info->records_drained = records_drained;
    info->acceleration_samples = acceleration_samples;
    info->overrun = ((status[1] & LSM6DSO_FIFO_OVERRUN_MASK) != 0U);
  }

  return true;
}

//自由落体、6D 姿态和中断输出配置
bool LSM6DSO_ConfigFreeFall(void)
{
  uint8_t reg;
  if (lsm6dso_i2c == NULL){return false;}
  /*
   * TAP_CFG0.lir = 1
   * 让中断保持锁存，避免 MCU 来不及响应时脉冲被错过。
   */
  if (ReadReg(LSM6DSO_REG_TAP_CFG0, &reg) != HAL_OK){return false;}
  reg |= 0x01U;
  if (WriteReg(LSM6DSO_REG_TAP_CFG0, reg) != HAL_OK){return false;}
  /*
   * WAKE_UP_DUR[7] = free-fall duration MSB
   * FREE_FALL[7:3]  = free-fall duration LSB + threshold
   *
   * 这里先用较容易验证的一组参数：
   *   - 持续时间更短
   *   - 阈值更高一些
   * 这样你在做台面/软垫自由下落实验时更容易看到中断。
   */
  if (ReadReg(LSM6DSO_REG_WAKE_UP_DUR, &reg) != HAL_OK){return false;}
  reg &= (uint8_t)~0x80U;
  if (WriteReg(LSM6DSO_REG_WAKE_UP_DUR, reg) != HAL_OK){return false;}
  reg = (uint8_t)((3U << 3) | 7U);
  if (WriteReg(LSM6DSO_REG_FREE_FALL, reg) != HAL_OK){return false;}
  /*
   * TAP_THS_6D.sixd_ths = 60deg
   *
   * 官方枚举：
   *   0: 80deg
   *   1: 70deg
   *   2: 60deg
   *   3: 50deg
   *
   * 这里选 60deg。它比 50deg 更不容易因骑行颠簸误判，
   * 又比 70/80deg 更容易在真实侧倒、前倒、后倒时切换姿态。
   */
  if (ReadReg(LSM6DSO_REG_TAP_THS_6D, &reg) != HAL_OK){return false;}
  reg &= (uint8_t)~0x60U;
  reg |= (uint8_t)(2U << 5);
  reg &= (uint8_t)~0x80U;  /* d4d_en=0，保持完整 6D，不屏蔽 Z 轴事件。 */
  if (WriteReg(LSM6DSO_REG_TAP_THS_6D, reg) != HAL_OK){return false;}
  /*
   * CTRL8_XL.low_pass_on_6d = 1
   *
   * 这是 ST 官方 orientation 示例里打开的滤波选项。
   * 6D 用加速度判断朝向，骑行/跌倒测试时会有高频震动，
   * 让 6D 走 LPF2 能减少姿态源在边界附近乱跳。
   */
  if (ReadReg(LSM6DSO_REG_CTRL8_XL, &reg) != HAL_OK)
  {
    return false;
  }
  reg |= 0x01U;
  if (WriteReg(LSM6DSO_REG_CTRL8_XL, reg) != HAL_OK)
  {
    return false;
  }
  /*
   * MD1_CFG.int1_6d = 1
   * 把 6D 姿态变化事件路由到 INT1 引脚。
   *
   * 你的板上 INT1 接 PC4/EXTI4，INT2 接 PC5/EXTI9_5。
   * free-fall 和 6D 分线输出，调试时最直观。
   */
  if (ReadReg(LSM6DSO_REG_MD1_CFG, &reg) != HAL_OK)
  {
    return false;
  }
  reg |= 0x04U;
  if (WriteReg(LSM6DSO_REG_MD1_CFG, reg) != HAL_OK)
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

bool LSM6DSO_Read6DSource(Lsm6dso6dSource *source)
{
  uint8_t reg;

  if (source == NULL || lsm6dso_i2c == NULL)
  {
    return false;
  }

  /*
   * D6D_SRC 位定义来自官方 lsm6dso_reg.h：
   *   bit0 XL, bit1 XH, bit2 YL, bit3 YH, bit4 ZL, bit5 ZH, bit6 D6D_IA
   *
   * 注意：D6D_SRC 给的是“当前重力主要落在哪个轴的哪一侧”，
   * 它不是 pitch/roll/yaw 连续角度。
   */
  if (ReadReg(LSM6DSO_REG_D6D_SRC, &reg) != HAL_OK)
  {
    return false;
  }

  source->raw = reg;
  source->x_low = ((reg & 0x01U) != 0U);
  source->x_high = ((reg & 0x02U) != 0U);
  source->y_low = ((reg & 0x04U) != 0U);
  source->y_high = ((reg & 0x08U) != 0U);
  source->z_low = ((reg & 0x10U) != 0U);
  source->z_high = ((reg & 0x20U) != 0U);
  source->event = ((reg & 0x40U) != 0U);
  return true;
}

bool LSM6DSO_Is6DNormalUpright(bool *normal)
{
  Lsm6dso6dSource source;

  if (normal == NULL)
  {
    return false;
  }

  if (!LSM6DSO_Read6DSource(&source))
  {
    return false;
  }

  /*
   * 本项目真实安装方向：
   *   X 正向向右，Y 正向向上，Z 正向向后。
   *
   * 头盔正常直立时，Y 正向朝上，所以认为 YH 是“正常姿态”。
   * 如果你实测直立串口打印不是 YH，而是 YL，说明模块坐标或焊接方向与预期相反，
   * 只需要把这里改成 source.y_low 即可。
   */
  *normal = source.y_high;
  return true;
}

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
                       I2C_MEMADD_SIZE_8BIT, raw, sizeof(raw), LSM6DSO_I2C_TIMEOUT_MS) != HAL_OK)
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

  sample->temp_c = (temp_raw / 256.0f) + 25.0f;
  return true;
}
