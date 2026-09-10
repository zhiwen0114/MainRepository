#include "math_accel_service.h"

/*
 * 文件名：math_accel_service.c
 *
 * 文件定位：
 *   STM32G474 CORDIC / FMAC 数学加速器的工程封装。
 *
 * 本文件的核心目标：
 *   让上层 IMU/应用代码仍然像调用普通数学函数一样使用硬件加速，
 *   不需要关心 CORDIC 的 Q1.31 定点格式、HAL 配置项和错误回退。
 *
 * 当前实现重点：CORDIC atan2(y, x)
 *   IMU 姿态角计算经常要用 atan2f()，F4 上通常只能靠 FPU/软件库；
 *   G474 的 CORDIC 可以用硬件迭代器完成相位计算，适合体现 G4 的特色。
 *
 * 当前谨慎点：FMAC 只初始化句柄，不实际接管滤波
 *   FMAC 更适合明确的 FIR/IIR 定点滤波器。
 *   本项目现有滤波非常轻，如果为了“用上 FMAC”强行迁移，会带来更多定点系数调试。
 */

#include <math.h>
#include <stdint.h>

/*
 * CORDIC 输入输出格式说明。
 *
 * ST HAL CORDIC 使用 Q1.31 定点数：
 *   - 输入向量 x/y 要落在 -1.0 ~ +1.0 范围内；
 *   - 输出 phase 也是 Q1.31，表示归一化角度。
 *
 * 对 PHASE 功能，输出的 Q1.31 数值可理解为 angle / pi：
 *   output = +1.0 约等于 +180°
 *   output = -1.0 约等于 -180°
 *
 * 因此转换到角度制时乘以 180 即可。
 */
#define MATH_ACCEL_Q31_SCALE_F        2147483648.0f
#define MATH_ACCEL_Q31_TO_DEG_F       (180.0f / MATH_ACCEL_Q31_SCALE_F)

/*
 * 向量幅值过小时，atan2 的方向容易被 ADC/IMU 噪声主导。
 * 这里直接返回失败，让调用者使用软件 atan2f() 回退。
 */
#define MATH_ACCEL_VECTOR_EPSILON     0.000001f

/*
 * CORDIC 计算超时。
 *
 * CORDIC 是片上硬件外设，正常计算远小于 1ms。
 * 这里给 1ms 只是为了避免异常时卡住主循环。
 */
#define MATH_ACCEL_CORDIC_TIMEOUT_MS  1U

/* 保存 CubeMX 初始化好的 CORDIC 句柄。 */
static CORDIC_HandleTypeDef *s_cordic = NULL;

/* 保存 CubeMX 初始化好的 FMAC 句柄，当前用于后续扩展预留。 */
static FMAC_HandleTypeDef *s_fmac = NULL;

/*
 * 把普通 float 压到 CORDIC 能接受的 Q1.31。
 *
 * value:
 *   已经缩放到 -1.0 ~ +1.0 附近的输入。
 *
 * 返回值：
 *   int32_t Q1.31 定点数。
 *
 * 为什么要留一点余量：
 *   +1.0 对 int32_t 来说没有完全对称的正数表示；
 *   如果直接乘 2^31，可能溢出到负数。
 */
static int32_t MathAccel_FloatToQ31(float value)
{
  if (value > 0.9999999f)
  {
    value = 0.9999999f;
  }
  else if (value < -1.0f)
  {
    value = -1.0f;
  }

  return (int32_t)(value * MATH_ACCEL_Q31_SCALE_F);
}

void MathAccelService_Init(CORDIC_HandleTypeDef *hcordic, FMAC_HandleTypeDef *hfmac)
{
  s_cordic = hcordic;
  s_fmac = hfmac;

  /*
   * FMAC 当前只保存句柄。
   * 这一行看似“没用”，实际是为了明确本模块已经接管 FMAC 句柄生命周期；
   * 后续新增滤波器时，不需要再改 main.c 的初始化结构。
   */
  (void)s_fmac;
}

bool MathAccelService_Atan2Deg(float y, float x, float *angle_deg)
{
  CORDIC_ConfigTypeDef config = {0};
  float abs_x;
  float abs_y;
  float scale;
  int32_t input_q31[2];
  int32_t output_q31 = 0;
  if ((s_cordic == NULL) || (angle_deg == NULL))
  {
    return false;
  }
  abs_x = fabsf(x);
  abs_y = fabsf(y);
  scale = (abs_x > abs_y) ? abs_x : abs_y;
  if (scale < MATH_ACCEL_VECTOR_EPSILON)
  {
    return false;
  }
  /*
   * PHASE 功能需要两个 32 位输入。
   *
   * 输入顺序按数学向量写成 x、y：
   *   input_q31[0] = x
   *   input_q31[1] = y
   *
   * 上层函数名仍然保持 atan2(y, x)，这样和标准库 atan2f(y, x) 的调用习惯一致。
   */
  input_q31[0] = MathAccel_FloatToQ31(x / scale);
  input_q31[1] = MathAccel_FloatToQ31(y / scale);
  config.Function = CORDIC_FUNCTION_PHASE;
  config.Precision = CORDIC_PRECISION_6CYCLES;
  config.Scale = CORDIC_SCALE_0;
  config.NbWrite = CORDIC_NBWRITE_2;
  config.NbRead = CORDIC_NBREAD_1;
  config.InSize = CORDIC_INSIZE_32BITS;
  config.OutSize = CORDIC_OUTSIZE_32BITS;
  if (HAL_CORDIC_Configure(s_cordic, &config) != HAL_OK)
  {
    return false;
  }
  if (HAL_CORDIC_Calculate(s_cordic,
                           input_q31,
                           &output_q31,
                           1U,
                           MATH_ACCEL_CORDIC_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }
  *angle_deg = (float)output_q31 * MATH_ACCEL_Q31_TO_DEG_F;
  return true;
}
