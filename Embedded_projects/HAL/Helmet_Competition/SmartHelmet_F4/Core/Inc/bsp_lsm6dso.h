#ifndef BSP_LSM6DSO_H
#define BSP_LSM6DSO_H

/*
 * 文件名：bsp_lsm6dso.h
 *
 * LSM6DSO 板级支持包接口。
 *
 * BSP 的意思是 Board Support Package：它不负责“头盔业务逻辑”，
 * 只负责把 STM32 HAL 的 I2C 读写封装成 LSM6DSO 可用的函数。
 *
 * 本文件对外提供：
 *   1. 传感器初始化
 *   2. 一次性读取加速度、陀螺仪、温度
 *   3. 配置 free-fall 硬件中断
 *   4. 轮询读取 free-fall 事件标志
 */

#include "imu_types.h"
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

/*
 * 一帧 LSM6DSO 采样数据。
 *
 * acc_g      : 加速度，单位 g，静止放平时某个轴大约为 +/-1g
 * gyro_dps   : 角速度，单位 degree per second，简称 dps
 * temp_c     : 芯片内部温度，单位摄氏度
 */
typedef struct {
  /*
   * acc_g:
   *   三轴加速度，单位 g。
   *   例如某个轴读到 1.000，表示该轴方向承受约 1g 重力加速度。
   */
  AxisFloat acc_g;

  /*
   * gyro_dps:
   *   三轴角速度，单位 dps。
   *   dps 是 degree per second，表示每秒转过多少度。
   */
  AxisFloat gyro_dps;

  /*
   * temp_c:
   *   LSM6DSO 内部温度，单位摄氏度。
   *   它不是环境温度，只能作为芯片温度参考。
   */
  float temp_c;
} Lsm6dsoSample;

/*
 * 初始化 LSM6DSO。
 *
 * hi2c      : CubeMX 生成的 I2C 句柄，例如 &hi2c1
 * who_am_i  : 可选输出，读到的 WHO_AM_I ID，正常应为 0x6C
 *
 * 返回 true 表示通信成功且芯片 ID 正确。
 */
bool LSM6DSO_Init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i);

/*
 * 读取一帧加速度、陀螺仪和温度数据。
 *
 * sample:
 *   输出参数。函数成功后写入物理单位数据。
 *
 * 返回值：
 *   true  : I2C 读取成功，并完成单位换算。
 *   false : I2C 读取失败或 sample 参数为空。
 */
bool LSM6DSO_ReadSample(Lsm6dsoSample *sample);

/*
 * 配置 LSM6DSO 内部 free-fall 检测，并把事件路由到 INT2 引脚。
 *
 * 硬件链路：
 *   LSM6DSO 内部 free-fall 判断 -> INT2 引脚 -> STM32 EXTI 引脚 -> HAL_GPIO_EXTI_Callback()
 *
 * 返回值：
 *   true  : 所有相关寄存器写入成功。
 *   false : I2C 未初始化或某个寄存器读写失败。
 */
bool LSM6DSO_ConfigFreeFall(void);

/*
 * 轮询 free-fall 标志位。
 *
 * 这个函数是 EXTI 中断的兜底：即使 INT2 线没有正确触发 STM32 中断，
 * 只要 LSM6DSO 内部产生过 free-fall 事件，主循环也有机会读到。
 */
bool LSM6DSO_ReadFreeFallFlag(bool *flag);

#endif /* BSP_LSM6DSO_H */
