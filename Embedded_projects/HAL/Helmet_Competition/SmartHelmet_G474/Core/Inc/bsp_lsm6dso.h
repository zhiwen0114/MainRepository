#ifndef BSP_LSM6DSO_H
#define BSP_LSM6DSO_H

/*
 * LSM6DSO 板级支持包接口。
 *
 * BSP 的意思是 Board Support Package：它不负责“头盔业务逻辑”，
 * 只负责把 STM32 HAL 的 I2C 读写封装成 LSM6DSO 可用的函数。
 *
 * 本文件对外提供：
 *   1. 传感器初始化
 *   2. 一次性读取加速度、陀螺仪、温度
 *   3. 配置 free-fall 硬件中断
 *   4. 配置 6D 硬件姿态检测中断
 *   5. 轮询读取 free-fall / 6D 事件标志
 */

#include "imu_types.h"
#include "stm32g4xx_hal.h"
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
  AxisFloat acc_g;
  AxisFloat gyro_dps;
  float temp_c;
} Lsm6dsoSample;

/*
 * LSM6DSO 硬件 6D 姿态源。
 *
 * 6D 不是“欧拉角”，而是芯片用加速度方向判断出的 6 个离散朝向：
 *   x_low/x_high : X 轴负向/正向接近竖直方向
 *   y_low/y_high : Y 轴负向/正向接近竖直方向
 *   z_low/z_high : Z 轴负向/正向接近竖直方向
 *
 * event 表示芯片检测到 6D 姿态切换事件。
 * raw 保存 D6D_SRC 原始寄存器值，串口调试时可以直接打印。
 */
typedef struct {
  bool event;
  bool x_low;
  bool x_high;
  bool y_low;
  bool y_high;
  bool z_low;
  bool z_high;
  uint8_t raw;
} Lsm6dso6dSource;

/*
 * 一次 FIFO 读取操作的状态信息。
 *
 * unread_records:
 *   读取前 FIFO 中尚未读取的记录总数。LSM6DSO 的每条 FIFO 记录由
 *   1 字节 TAG 和 6 字节三轴数据组成。
 *
 * records_drained:
 *   本次调用实际从 FIFO 弹出的记录数。即使遇到非加速度 TAG，记录也会被弹出，
 *   防止未知记录长期堵在 FIFO 队首。
 *
 * acceleration_samples:
 *   本次成功写入调用者 samples 数组的加速度样本数。
 *
 * overrun:
 *   true 表示 FIFO 曾经写满并覆盖过旧数据。正常10ms轮询时不应出现；
 *   如果持续出现，应增大单次读取容量或排查主循环阻塞。
 */
typedef struct {
  uint16_t unread_records;
  uint16_t records_drained;
  uint16_t acceleration_samples;
  bool overrun;
} Lsm6dsoFifoReadInfo;

/*
 * 初始化 LSM6DSO。
 *
 * hi2c      : CubeMX 生成的 I2C 句柄，例如 &hi2c1
 * who_am_i  : 可选输出，读到的 WHO_AM_I ID，正常应为 0x6C
 *
 * 返回 true 表示通信成功且芯片 ID 正确。
 */
bool LSM6DSO_Init(I2C_HandleTypeDef *hi2c, uint8_t *who_am_i);

/* 读取一帧加速度、陀螺仪和温度数据。 */
bool LSM6DSO_ReadSample(Lsm6dsoSample *sample);

/*
 * 配置 LSM6DSO 内部 free-fall 和 6D 检测。
 *
 * 当前路由约定：
 *   free-fall -> INT2
 *   6D 姿态变化 -> INT1
 */
bool LSM6DSO_ConfigFreeFall(void);

/*
 * 配置加速度 FIFO。
 *
 * 当前配置：
 *   - 仅将加速度计数据以 208Hz 写入 FIFO；
 *   - 陀螺仪、温度和时间戳不进入 FIFO；
 *   - 使用 Stream 模式，FIFO 满时覆盖最旧记录，不会停止采样；
 *   - watermark 设为8条，但第一版不占用额外中断，主循环仍按10ms轮询。
 *
 * FIFO的目的不是替代普通姿态采样，而是保存两次主循环读取之间的瞬时碰撞峰值。
 */
bool LSM6DSO_ConfigAccelFifo(void);

/*
 * 从 FIFO 中读取一批加速度样本。
 *
 * samples:
 *   调用者提供的加速度数组，输出单位为 g，坐标方向与芯片原始坐标一致。
 *
 * capacity:
 *   samples 数组最多能容纳多少个样本，同时也是本次最多弹出的 FIFO 记录数。
 *
 * sample_count:
 *   输出本次得到的有效加速度样本数量。
 *
 * info:
 *   可选输出，返回 FIFO 原始记录数、实际弹出数量和溢出标志。
 *
 * 返回 false 表示 I2C 读取失败或参数无效；返回 true 时 sample_count 可以为0，
 * 这只表示当前 FIFO 暂时没有新加速度样本。
 */
bool LSM6DSO_ReadAccelFifo(AxisFloat *samples,
                           uint16_t capacity,
                           uint16_t *sample_count,
                           Lsm6dsoFifoReadInfo *info);

/*
 * 轮询 free-fall 标志位。
 *
 * 这个函数是 EXTI 中断的兜底：即使 INT2 线没有正确触发 STM32 中断，
 * 只要 LSM6DSO 内部产生过 free-fall 事件，主循环也有机会读到。
 */
bool LSM6DSO_ReadFreeFallFlag(bool *flag);

/* 读取 D6D_SRC，得到当前硬件 6D 姿态源。 */
bool LSM6DSO_Read6DSource(Lsm6dso6dSource *source);

/*
 * 判断当前 6D 姿态是否为头盔正常直立姿态。
 *
 * 本项目安装方向：
 *   X 正向向右，Y 正向向上，Z 正向向后。
 * 因此正常戴在头上且直立时，硬件 6D 理应输出 YH。
 */
bool LSM6DSO_Is6DNormalUpright(bool *normal);

#endif /* BSP_LSM6DSO_H */
