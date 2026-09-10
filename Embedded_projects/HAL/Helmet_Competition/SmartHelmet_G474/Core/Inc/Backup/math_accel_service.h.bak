#ifndef MATH_ACCEL_SERVICE_H
#define MATH_ACCEL_SERVICE_H

/*
 * 文件名：math_accel_service.h
 *
 * 文件定位：
 *   STM32G474 数学硬件加速服务层。
 *
 * 为什么单独做这一层：
 *   G474 相比 F407/L4/L5 等常见验证平台，多了 CORDIC、FMAC 这类数学/DSP 加速器。
 *   但这些外设使用的是定点格式和专用 HAL 配置，直接散落在 imu_service.c 或
 *   helmet_app.c 里会让新手很难看懂，也不利于以后回退。
 *
 * 当前使用情况：
 *   - CORDIC：已用于 atan2(y, x) 角度计算，替代 IMU 姿态角里的 atan2f()。
 *   - FMAC：CubeMX 已使能，句柄在这里保存，后续可用于 FIR/IIR 滤波。
 *
 * FMAC 暂未替换现有滤波的原因：
 *   现有转向和姿势不正滤波都是很轻的一阶浮点低通，CPU 压力很小；
 *   FMAC 需要定点系数、内部缓冲区、输入/输出访问方式等配置，直接替换会明显增加
 *   调试复杂度。等 ADC/IMU 主链路稳定后，再把某个明确的滤波器迁移到 FMAC 更安全。
 */

#include "stm32g4xx_hal.h"

#include <stdbool.h>

/*
 * 初始化数学加速服务。
 *
 * hcordic:
 *   CubeMX 生成的 CORDIC 句柄，当前应传入 &hcordic。
 *
 * hfmac:
 *   CubeMX 生成的 FMAC 句柄，当前应传入 &hfmac。
 *   本版本先保存句柄并检查是否存在，暂不启动具体滤波任务。
 */
void MathAccelService_Init(CORDIC_HandleTypeDef *hcordic, FMAC_HandleTypeDef *hfmac);

/*
 * 使用 CORDIC 计算 atan2(y, x)，输出角度制。
 *
 * y:
 *   数学意义上的 y 分量，也就是 atan2(y, x) 的第一个参数。
 *
 * x:
 *   数学意义上的 x 分量，也就是 atan2(y, x) 的第二个参数。
 *
 * angle_deg:
 *   输出角度，范围约为 -180° 到 +180°。
 *
 * 返回 true:
 *   CORDIC 计算成功，angle_deg 来自硬件加速器。
 *
 * 返回 false:
 *   CORDIC 未初始化、输入接近 0、配置失败或计算失败。
 *   调用者应使用 atan2f() 做软件回退。
 */
bool MathAccelService_Atan2Deg(float y, float x, float *angle_deg);

#endif /* MATH_ACCEL_SERVICE_H */
