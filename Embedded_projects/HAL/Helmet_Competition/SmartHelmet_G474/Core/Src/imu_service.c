#include "imu_service.h"
#include "math_accel_service.h"

/*
 * 这一层不碰寄存器，只负责把 LSM6DSO 输出整理成“业务能直接用”的姿态量。
 *
 * 核心思想：
 *   1. 先把芯片原始坐标映射到头盔安装坐标系
 *   2. 用加速度估算前后俯仰角
 *   3. 用陀螺仪 Y 轴估算水平扭头速度
 *   4. 对陀螺仪零偏做一次上电校准，并在静止时缓慢修正
 */

#include <math.h>

#define RAD_TO_DEG                   57.2957795f

/* 小于这个角速度时直接视作 0，避免串口输出和状态机被噪声抖动。 */
#define YAW_RATE_DEADBAND_DPS        2.0f

/* 只有在接近静止时，才允许把“慢慢漂掉的零偏”再微调一点。 */
#define YAW_STILL_RAW_LIMIT_DPS      6.0f

/* 零偏自适应步长，越小越稳，越大越容易追漂移。 */
#define YAW_BIAS_ADAPT_ALPHA         0.01f

/* gyro Y 的零偏估计。 */
static float gyro_y_bias_dps = 0.0f;

/* 对 gyro Y 做一个很轻的低通滤波，降低瞬时噪声。 */
static float filtered_gyro_y_dps = 0.0f;

/*
 * 姿态角计算辅助函数。
 *
 * 优先使用 G474 的 CORDIC 硬件加速器计算 atan2(y, x)。
 * 如果 CORDIC 未初始化、忙、超时或输入异常，则自动回退到标准库 atan2f()。
 *
 * 这样做的好处：
 *   1. 能发挥 G474 的 CORDIC 特性；
 *   2. 不会因为数学加速器偶发失败导致 IMU 姿态完全失效；
 *   3. 上层姿态公式仍然保持 atan2 的数学表达，新手更容易看懂。
 */
static float ImuService_Atan2Deg(float y, float x)
{
  float angle_deg;

  if (MathAccelService_Atan2Deg(y, x, &angle_deg))
  {
    return angle_deg;
  }

  return atan2f(y, x) * RAD_TO_DEG;
}

/*
 * 坐标映射函数。
 *
 * 当前你的 IMU 实际安装方向已经约定成：
 *   X = 右
 *   Y = 上
 *   Z = 后
 *
 * 这里目前是直接透传，因为底层采样已经按这个坐标解释。
 * 如果后面你改了贴装方向，只需要在这里改映射，不用重写业务逻辑。
 */
static void ApplyMountTransform(const AxisFloat *sensor, AxisFloat *mounted)
{
  mounted->x = sensor->x;
  mounted->y = sensor->y;
  mounted->z = sensor->z;
}

void ImuService_Reset(void)
{
  gyro_y_bias_dps = 0.0f;
  filtered_gyro_y_dps = 0.0f;
}

bool ImuService_CalibrateGyroY(uint32_t sample_count, uint32_t delay_ms, float *bias_dps)
{
  float sum = 0.0f;

  ImuService_Reset();

  for (uint32_t i = 0; i < sample_count; i++)
  {
    Lsm6dsoSample sample;
    AxisFloat gyro_mounted;

    if (!LSM6DSO_ReadSample(&sample))
    {
      return false;
    }

    ApplyMountTransform(&sample.gyro_dps, &gyro_mounted);
    sum += gyro_mounted.y;
    HAL_Delay(delay_ms);
  }

  gyro_y_bias_dps = sum / (float)sample_count;
  filtered_gyro_y_dps = gyro_y_bias_dps;

  if (bias_dps != NULL)
  {
    *bias_dps = gyro_y_bias_dps;
  }

  return true;
}

void ImuService_Update(const Lsm6dsoSample *sample, uint32_t elapsed_ms, ImuPose *pose)
{
  float raw_gyro_y_dps;
  float yaw_rate_dps;
  bool yaw_still;
  (void)elapsed_ms;
  ApplyMountTransform(&sample->acc_g, &pose->acc_mounted_g);
  ApplyMountTransform(&sample->gyro_dps, &pose->gyro_mounted_dps);
  /*
   * 前后俯仰角 pitch_fwd_deg：
   *   用加速度方向估算重力方向，从而得到前后倾角。
   *   当前安装坐标下，Y 是上、Z 是后，因此这里用 Y/Z 组合来估算前后俯仰。
   */
  pose->pitch_fwd_deg = ImuService_Atan2Deg(-pose->acc_mounted_g.z,
                                            pose->acc_mounted_g.y);
  /*
   * 左右滚转角 roll_right_deg：
   *   这主要用于串口观察和调试坐标是否正确。
   */
  pose->roll_right_deg = ImuService_Atan2Deg(pose->acc_mounted_g.x,
                                             pose->acc_mounted_g.y);
  /*
   * 用 gyro Y 作为水平扭头角速度。
   * 先低通，再减零偏，最后加一个死区。
   */
  raw_gyro_y_dps = pose->gyro_mounted_dps.y;
  filtered_gyro_y_dps = 0.8f * filtered_gyro_y_dps + 0.2f * raw_gyro_y_dps;
  yaw_rate_dps = filtered_gyro_y_dps - gyro_y_bias_dps;
  /*
   * 只有当动作非常接近静止时，才允许零偏缓慢自适应。
   * 这样能压住长期温漂，但不会在扭头动作过程中把有效信号吃掉。
   */
  yaw_still = fabsf(raw_gyro_y_dps - gyro_y_bias_dps) < YAW_STILL_RAW_LIMIT_DPS;
  if (yaw_still)
  {
    gyro_y_bias_dps = (1.0f - YAW_BIAS_ADAPT_ALPHA) * gyro_y_bias_dps +
                      YAW_BIAS_ADAPT_ALPHA * filtered_gyro_y_dps;
    yaw_rate_dps = filtered_gyro_y_dps - gyro_y_bias_dps;
  }
  if (fabsf(yaw_rate_dps) < YAW_RATE_DEADBAND_DPS)
  {
    yaw_rate_dps = 0.0f;
  }
  pose->yaw_rate_dps = yaw_rate_dps;
  pose->temp_c = sample->temp_c;
}
