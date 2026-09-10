#ifndef BMI088_CONFIG_HPP
#define BMI088_CONFIG_HPP

#include <cstdint>
#include "spiConfig.hpp"

namespace bmi088Config
{
	// =========================================================================
	//                            Global Constants
	// =========================================================================

	/** @brief 传感器通信延时参数 */
	namespace Delay
	{
		static constexpr uint32_t LONG_TIME_MS		   = 80;  ///< 软复位后等待时间, 单位: ms
		static constexpr uint32_t COM_WAIT_US		   = 150; ///< SPI/I2C 通信间隙等待, 单位: us
		static constexpr uint32_t POWER_ON_DEBOUNCE_MS = 2;	  ///< 初始化完成后等待时间, 单位: ms
	} // namespace Delay

	/** @brief I2C 地址, 当前工程使用 SPI 时不生效 */
	namespace I2C_Addr
	{
		static constexpr uint8_t ACCEL = (0x18 << 1); ///< 加速度计 7-bit I2C 地址 0x18 左移后的 HAL 地址
		static constexpr uint8_t GYRO  = (0x68 << 1); ///< 陀螺仪 7-bit I2C 地址 0x68 左移后的 HAL 地址
	} // namespace I2C_Addr

	/** @brief 初始化和自检错误代码 */
	enum class Error : uint8_t
	{
		None				 = 0x00, ///< 无错误
		Acc_Pwr_Ctrl_Error	 = 0x01, ///< 加速度计电源开关配置失败 (ACC_PWR_CTRL, 0x7D)
		Acc_Pwr_Conf_Error	 = 0x02, ///< 加速度计电源模式配置失败 (ACC_PWR_CONF, 0x7C, Active/Suspend)
		Acc_Conf_Error		 = 0x03, ///< 加速度计带宽/ODR 配置失败 (ACC_CONF, 0x40)
		Acc_Self_Test_Error	 = 0x04, ///< 加速度计自检配置或结果检查失败 (ACC_SELF_TEST, 0x6D)
		Acc_Range_Error		 = 0x05, ///< 加速度计量程配置失败 (ACC_RANGE, 0x41)
		Int1_IO_Ctrl_Error	 = 0x06, ///< 加速度计 INT1 输入输出, 推挽/开漏或有效电平配置失败 (INT1_IO_CONF, 0x53)
		Int_Map_Error		 = 0x07, ///< 加速度计数据就绪中断映射到 INT1/INT2 失败 (INT_MAP_DATA, 0x58)
		Gyro_Range_Error	 = 0x08, ///< 陀螺仪角速度量程配置失败 (GYRO_RANGE, 0x0F)
		Gyro_Bandwidth_Error = 0x09, ///< 陀螺仪 ODR/滤波带宽配置失败 (GYRO_BANDWIDTH, 0x10)
		Gyro_Lpm1_Error		 = 0x0A, ///< 陀螺仪电源模式配置失败 (GYRO_LPM1, 0x11)
		Gyro_Ctrl_Error		 = 0x0B, ///< 陀螺仪新数据中断使能配置失败 (GYRO_INT_CTRL, 0x15)
		Gyro_Int_Conf_Error	 = 0x0C, ///< 陀螺仪 INT3/INT4 推挽/开漏或有效电平配置失败 (INT3_INT4_IO_CONF, 0x16)
		Gyro_Int_Map_Error	 = 0x0D, ///< 陀螺仪数据就绪中断映射到 INT3/INT4 失败 (INT3_INT4_IO_MAP, 0x18)

		Self_Test_Accel_Fail = 0x80, ///< 自检结果: 加速度计异常
		Self_Test_Gyro_Fail	 = 0x40, ///< 自检结果: 陀螺仪异常
		No_Sensor			 = 0xFF	 ///< 无法通信, Chip ID 不匹配
	};

	// =========================================================================
	//                          Accelerometer (加速度计)
	// =========================================================================
	namespace Accel
	{
		// ---------------------------------------------------------------------
		//                          常量 constexpr
		// ---------------------------------------------------------------------

		/** @brief 加速度计灵敏度换算系数, 原始 int16 数据乘该系数后得到 m/s^2 */
		namespace Sensitivity
		{
			static constexpr float G_3	= 0.0008974358974f;	 ///< +/- 3g, 约 10923 LSB/g, 单位: m/s^2/LSB
			static constexpr float G_6	= 0.00179443359375f; ///< +/- 6g, 约 5461 LSB/g, 单位: m/s^2/LSB
			static constexpr float G_12 = 0.0035888671875f;	 ///< +/- 12g, 约 2731 LSB/g, 单位: m/s^2/LSB
			static constexpr float G_24 = 0.007177734375f;	 ///< +/- 24g, 约 1365 LSB/g, 单位: m/s^2/LSB
		} // namespace Sensitivity

		/** @brief 加速度计寄存器地址映射 */
		namespace Reg
		{
			static constexpr uint8_t CHIP_ID = 0x00; ///< ACC_CHIP_ID, 期望读回 0x1E
			static constexpr uint8_t ERROR	 = 0x02; ///< ACC_ERR_REG, 错误状态寄存器
			static constexpr uint8_t STATUS	 = 0x03; ///< ACC_STATUS, bit7 为数据就绪状态

			// --- 数据寄存器, Little Endian ---
			static constexpr uint8_t X_L = 0x12; ///< ACC_X_LSB
			static constexpr uint8_t X_M = 0x13; ///< ACC_X_MSB
			static constexpr uint8_t Y_L = 0x14; ///< ACC_Y_LSB
			static constexpr uint8_t Y_M = 0x15; ///< ACC_Y_MSB
			static constexpr uint8_t Z_L = 0x16; ///< ACC_Z_LSB
			static constexpr uint8_t Z_M = 0x17; ///< ACC_Z_MSB

			// --- 传感器时间 ---
			static constexpr uint8_t TIME_L = 0x18; ///< SENSORTIME_0, 传感器时间低字节
			static constexpr uint8_t TIME_M = 0x19; ///< SENSORTIME_1, 传感器时间中字节
			static constexpr uint8_t TIME_H = 0x1A; ///< SENSORTIME_2, 传感器时间高字节

			static constexpr uint8_t INT_STAT_1 = 0x1D; ///< INT_STAT_1, bit7 为加速度计 DRDY 中断状态

			// --- 温度 ---
			static constexpr uint8_t TEMP_M = 0x22; ///< TEMP_MSB, 温度高字节
			static constexpr uint8_t TEMP_L = 0x23; ///< TEMP_LSB, 温度低字节

			// --- 配置 ---
			static constexpr uint8_t CONF  = 0x40; ///< ACC_CONF, 配置 ODR 和带宽
			static constexpr uint8_t RANGE = 0x41; ///< ACC_RANGE, 配置 +/- 3g/6g/12g/24g

			// --- 中断 IO 控制 ---
			static constexpr uint8_t INT1_IO_CTRL = 0x53; ///< INT1_IO_CONF, 配置 INT1 输入输出和电气特性
			static constexpr uint8_t INT2_IO_CTRL = 0x54; ///< INT2_IO_CONF, 配置 INT2 输入输出和电气特性
			static constexpr uint8_t INT_MAP_DATA = 0x58; ///< INT_MAP_DATA, 映射 DRDY/FIFO 中断到 INT1/INT2

			// --- 系统控制 ---
			static constexpr uint8_t SELF_TEST	= 0x6D; ///< ACC_SELF_TEST, 加速度计自检控制
			static constexpr uint8_t PWR_CONF	= 0x7C; ///< ACC_PWR_CONF, Active/Suspend 模式配置
			static constexpr uint8_t PWR_CTRL	= 0x7D; ///< ACC_PWR_CTRL, 加速度计和温度传感器开关
			static constexpr uint8_t SOFT_RESET = 0x7E; ///< ACC_SOFTRESET, 写入 0xB6 触发软复位
		} // namespace Reg

		namespace Mask
		{
			// ACC_STATUS (0x03)
			static constexpr uint8_t Drdy = (1 << 7); ///< drdy_acc, 加速度计数据就绪状态位

			// ACC_ERR_REG (0x02)
			static constexpr uint8_t Config_Err = (1 << 2); ///< config_err, 配置错误
			static constexpr uint8_t Fatal_Err	= (1 << 0); ///< fatal_err, 致命错误

			// INT_STAT_1 (0x1D)
			static constexpr uint8_t Drdy_Int = (1 << 7); ///< drdy_int, 数据就绪中断触发位
		} // namespace Mask

		/**
		 * @brief 加速度计中断映射
		 * @addr  INT_MAP_DATA (0x58)
		 */
		namespace IntMap
		{
			static constexpr uint8_t Int1_Drdy = (1 << 2); ///< Int1_drdy, 将数据就绪中断映射到 INT1
			static constexpr uint8_t Int2_Drdy = (1 << 6); ///< Int2_drdy, 将数据就绪中断映射到 INT2
		} // namespace IntMap

		namespace Temperature
		{
			// 温度计算公式: Temp_degC = Raw_Int11 * 0.125 + 23.0
			static constexpr float TEMP_FACTOR = 0.125f; ///< 温度 LSB 换算系数, 单位: degC/LSB
			static constexpr float TEMP_OFFSET = 23.0f;	 ///< 温度偏移, 单位: degC
		} // namespace Temperature

		// --- 常量 ---
		static constexpr uint8_t CHIP_ID_VALUE	= 0x1E; ///< ACC_CHIP_ID 期望读回值
		static constexpr uint8_t SOFT_RESET_CMD = 0xB6; ///< 写入 ACC_SOFTRESET 后触发加速度计软复位
		static constexpr uint8_t WRITE_REG_NUM	= 0x06; ///< 加速度计初始化写入寄存器数量
		static constexpr uint8_t CONF_MUST_SET	= 0x80; ///< ACC_CONF 的 acc_bwp 高位, 与 Bandwidth 枚举组合成 0x80/0x90/0xA0

		// ---------------------------------------------------------------------
		//                         配置枚举
		// ---------------------------------------------------------------------

		/**
		 * @brief 加速度计滤波器带宽配置
		 * @addr  ACC_CONF (0x40) [6:4]
		 */
		enum class Bandwidth : uint8_t
		{
			OSR4_HighDelay	= (0x0 << 4), ///< acc_bwp = 0x80, OSR4, 强滤波, 高延迟
			OSR2_MidDelay	= (0x1 << 4), ///< acc_bwp = 0x90, OSR2, 中等滤波
			Normal_LowDelay = (0x2 << 4)  ///< acc_bwp = 0xA0, Normal, 弱滤波, 低延迟
		};

		/**
		 * @brief 加速度计输出数据速率
		 * @addr  ACC_CONF (0x40) [3:0]
		 */
		enum class ODR : uint8_t
		{
			Hz_12_5 = 0x05, ///< 12.5 Hz
			Hz_25	= 0x06, ///< 25 Hz
			Hz_50	= 0x07, ///< 50 Hz
			Hz_100	= 0x08, ///< 100 Hz
			Hz_200	= 0x09, ///< 200 Hz
			Hz_400	= 0x0A, ///< 400 Hz
			Hz_800	= 0x0B, ///< 800 Hz
			Hz_1600 = 0x0C	///< 1600 Hz
		};

		/**
		 * @brief 加速度计量程
		 * @addr  ACC_RANGE (0x41) [1:0]
		 */
		enum class Range : uint8_t
		{
			G_3	 = 0x00, ///< +/- 3g
			G_6	 = 0x01, ///< +/- 6g
			G_12 = 0x02, ///< +/- 12g
			G_24 = 0x03	 ///< +/- 24g
		};

		/**
		 * @brief 加速度计 INT1/INT2 引脚电气特性
		 * @addr  INT1_IO_CONF (0x53) / INT2_IO_CONF (0x54)
		 */
		enum class IntPinConfig : uint8_t
		{
			Output_Disable = 0x00,	   ///< intx_out = 0, 关闭输出
			Output_Enable  = (1 << 3), ///< intx_out = 1, 开启输出

			PushPull  = (0 << 2), ///< intx_od = 0, 推挽输出
			OpenDrain = (1 << 2), ///< intx_od = 1, 开漏输出

			ActiveLow  = (0 << 1), ///< intx_lvl = 0, 低电平有效
			ActiveHigh = (1 << 1)  ///< intx_lvl = 1, 高电平有效
		};

		/** @brief 加速度计电源模式, ACC_PWR_CONF (0x7C) */
		enum class PowerMode : uint8_t
		{
			Active	= 0x00, ///< Active mode, 正常采样
			Suspend = 0x03	///< Suspend mode, 省电挂起
		};

		/** @brief 加速度计电源开关, ACC_PWR_CTRL (0x7D) */
		enum class PowerSwitch : uint8_t
		{
			OFF = 0x00, ///< 清零 ACC_PWR_CTRL, 关闭加速度计和温度传感器
			ON	= 0x04	///< 写入 0x04, 开启加速度计和温度传感器
		};
	} // namespace Accel

	// =========================================================================
	//                            Gyroscope (陀螺仪)
	// =========================================================================
	namespace Gyro
	{
		// ---------------------------------------------------------------------
		//                          常量 constexpr
		// ---------------------------------------------------------------------

		/** @brief 陀螺仪零漂补偿, 当前值为当前板在约 50 degC 附近实测值 */
		namespace offsetCompensation
		{
			static constexpr float X_COMPENSATION = 0.00517487370f;	 ///< X 轴角速度零漂补偿, 单位: rad/s
			static constexpr float Y_COMPENSATION = -0.00494452846f; ///< Y 轴角速度零漂补偿, 单位: rad/s
			static constexpr float Z_COMPENSATION = -0.00068286870f; ///< Z 轴角速度零漂补偿, 单位: rad/s
		} // namespace offsetCompensation

		/** @brief 陀螺仪灵敏度换算系数, 原始 int16 数据乘该系数后得到 rad/s */
		namespace Sensitivity
		{
			static constexpr float DPS_2000 = 0.0010652644f; ///< +/- 2000 deg/s, 16.384 LSB/(deg/s), 单位: rad/s/LSB
			static constexpr float DPS_1000 = 0.0005326322f; ///< +/- 1000 deg/s, 32.768 LSB/(deg/s), 单位: rad/s/LSB
			static constexpr float DPS_500	= 0.0002663161f; ///< +/- 500 deg/s, 65.536 LSB/(deg/s), 单位: rad/s/LSB
			static constexpr float DPS_250	= 0.0001331580f; ///< +/- 250 deg/s, 131.072 LSB/(deg/s), 单位: rad/s/LSB
			static constexpr float DPS_125	= 0.0000665790f; ///< +/- 125 deg/s, 262.144 LSB/(deg/s), 单位: rad/s/LSB
		} // namespace Sensitivity

		/** @brief 陀螺仪寄存器地址映射 */
		namespace Reg
		{
			static constexpr uint8_t CHIP_ID = 0x00; ///< GYRO_CHIP_ID, 期望读回 0x0F

			// --- 数据寄存器, Little Endian ---
			static constexpr uint8_t X_L = 0x02; ///< RATE_X_LSB
			static constexpr uint8_t X_H = 0x03; ///< RATE_X_MSB
			static constexpr uint8_t Y_L = 0x04; ///< RATE_Y_LSB
			static constexpr uint8_t Y_H = 0x05; ///< RATE_Y_MSB
			static constexpr uint8_t Z_L = 0x06; ///< RATE_Z_LSB
			static constexpr uint8_t Z_H = 0x07; ///< RATE_Z_MSB

			static constexpr uint8_t INT_STAT_1 = 0x0A; ///< GYRO_INT_STAT_1, bit7 为 gyro_drdy

			// --- 配置 ---
			static constexpr uint8_t RANGE	   = 0x0F; ///< GYRO_RANGE, 配置 +/- 125 到 +/- 2000 deg/s
			static constexpr uint8_t BANDWIDTH = 0x10; ///< GYRO_BANDWIDTH, 配置 ODR 和滤波带宽
			static constexpr uint8_t LPM1	   = 0x11; ///< GYRO_LPM1, 配置 Normal/Suspend/Deep Suspend

			static constexpr uint8_t SOFT_RESET = 0x14; ///< GYRO_SOFTRESET, 写入 0xB6 触发软复位
			static constexpr uint8_t CTRL		= 0x15; ///< GYRO_INT_CTRL, 配置新数据中断和 FIFO 中断使能

			static constexpr uint8_t INT3_INT4_IO_CONF = 0x16; ///< INT3_INT4_IO_CONF, 配置 INT3/INT4 电气特性
			static constexpr uint8_t INT3_INT4_IO_MAP  = 0x18; ///< INT3_INT4_IO_MAP, 映射数据就绪中断到 INT3/INT4
			static constexpr uint8_t SELF_TEST		   = 0x3C; ///< GYRO_SELF_TEST, 陀螺仪自检控制和状态
		} // namespace Reg

		/**
		 * @brief 陀螺仪 INT3/INT4 引脚电气特性
		 * @addr  INT3_INT4_IO_CONF (0x16)
		 * @note  Int4 使用 bit3/bit2, Int3 使用 bit1/bit0.
		 */
		namespace IntPinConfig
		{
			static constexpr uint8_t Int4_PushPull	 = (0 << 3); ///< Int4_od = 0, INT4 推挽输出
			static constexpr uint8_t Int4_OpenDrain	 = (1 << 3); ///< Int4_od = 1, INT4 开漏输出
			static constexpr uint8_t Int4_ActiveLow	 = (0 << 2); ///< Int4_lvl = 0, INT4 低电平有效
			static constexpr uint8_t Int4_ActiveHigh = (1 << 2); ///< Int4_lvl = 1, INT4 高电平有效

			static constexpr uint8_t Int3_PushPull	 = (0 << 1); ///< Int3_od = 0, INT3 推挽输出
			static constexpr uint8_t Int3_OpenDrain	 = (1 << 1); ///< Int3_od = 1, INT3 开漏输出
			static constexpr uint8_t Int3_ActiveLow	 = (0 << 0); ///< Int3_lvl = 0, INT3 低电平有效
			static constexpr uint8_t Int3_ActiveHigh = (1 << 0); ///< Int3_lvl = 1, INT3 高电平有效
		} // namespace IntPinConfig

		namespace Mask
		{
			// GYRO_INT_STAT_1 (0x0A)
			static constexpr uint8_t Drdy = (1 << 7); ///< gyro_drdy, 陀螺仪数据就绪状态位

			// GYRO_INT_CTRL (0x15)
			static constexpr uint8_t Drdy_Int_En = (1 << 7); ///< data_en, 使能新数据中断触发
			static constexpr uint8_t Fifo_Int_En = (1 << 6); ///< fifo_en, 使能 FIFO 中断触发

			// GYRO_SELF_TEST (0x3C)
			static constexpr uint8_t Rate_Ok   = (1 << 4); ///< rate_ok, 自检速率检查通过
			static constexpr uint8_t Bist_Fail = (1 << 2); ///< bist_fail, 内置自检失败
			static constexpr uint8_t Bist_Rdy  = (1 << 1); ///< bist_rdy, 内置自检完成
			static constexpr uint8_t Trig_Bist = (1 << 0); ///< trig_bist, 触发内置自检
		} // namespace Mask

		// --- 常量 ---
		static constexpr uint8_t CHIP_ID_VALUE	= 0x0F; ///< GYRO_CHIP_ID 期望读回值
		static constexpr uint8_t SOFT_RESET_CMD = 0xB6; ///< 写入 GYRO_SOFTRESET 后触发陀螺仪软复位
		static constexpr uint8_t BW_MUST_SET	= 0x80; ///< GYRO_BANDWIDTH bit7 读回恒为 1, 带上该位用于写后读回校验
		static constexpr uint8_t WRITE_REG_NUM	= 0x06; ///< 陀螺仪初始化写入寄存器数量

		// ---------------------------------------------------------------------
		//                         配置枚举
		// ---------------------------------------------------------------------

		/**
		 * @brief 陀螺仪量程
		 * @addr  GYRO_RANGE (0x0F) [2:0]
		 */
		enum class Range : uint8_t
		{
			DPS_2000 = 0x00, ///< +/- 2000 deg/s
			DPS_1000 = 0x01, ///< +/- 1000 deg/s
			DPS_500	 = 0x02, ///< +/- 500 deg/s
			DPS_250	 = 0x03, ///< +/- 250 deg/s
			DPS_125	 = 0x04	 ///< +/- 125 deg/s
		};

		/**
		 * @brief 陀螺仪带宽与 ODR 组合配置
		 * @addr  GYRO_BANDWIDTH (0x10) [3:0]
		 */
		enum class BandwidthODR : uint8_t
		{
			ODR_2000_Filter_532 = 0x00, ///< ODR 2000 Hz, filter bandwidth 532 Hz
			ODR_2000_Filter_230 = 0x01, ///< ODR 2000 Hz, filter bandwidth 230 Hz
			ODR_1000_Filter_116 = 0x02, ///< ODR 1000 Hz, filter bandwidth 116 Hz
			ODR_400_Filter_47	= 0x03, ///< ODR 400 Hz, filter bandwidth 47 Hz
			ODR_200_Filter_23	= 0x04, ///< ODR 200 Hz, filter bandwidth 23 Hz
			ODR_100_Filter_12	= 0x05, ///< ODR 100 Hz, filter bandwidth 12 Hz
			ODR_200_Filter_64	= 0x06, ///< ODR 200 Hz, filter bandwidth 64 Hz
			ODR_100_Filter_32	= 0x07	///< ODR 100 Hz, filter bandwidth 32 Hz
		};

		/** @brief 陀螺仪电源模式, GYRO_LPM1 (0x11) */
		enum class PowerMode : uint8_t
		{
			Normal		= 0x00, ///< Normal mode
			Suspend		= 0x80, ///< Suspend mode
			DeepSuspend = 0x20	///< Deep suspend mode
		};

		/**
		 * @brief 陀螺仪数据就绪中断映射
		 * @addr  INT3_INT4_IO_MAP (0x18)
		 */
		enum class IntMap : uint8_t
		{
			None = 0x00, ///< 不映射数据就绪中断
			Int3 = 0x01, ///< 将数据就绪中断映射到 INT3
			Int4 = 0x80, ///< 将数据就绪中断映射到 INT4
			Both = 0x81	 ///< 将数据就绪中断同时映射到 INT3 和 INT4
		};
	} // namespace Gyro

	// =========================================================================
	//                            BMI088 Module Types
	// =========================================================================

	/**
	 * @brief BMI088构造配置.
	 */
	struct Config
	{
		spiType *accel_spi{}; // 加速度计SPI逻辑实例.
		spiType *gyro_spi{};  // 陀螺仪SPI逻辑实例.

		float gyro_offset_x{Gyro::offsetCompensation::X_COMPENSATION}; ///< X轴角速度零漂补偿, 单位: rad/s.
		float gyro_offset_y{Gyro::offsetCompensation::Y_COMPENSATION}; ///< Y轴角速度零漂补偿, 单位: rad/s.
		float gyro_offset_z{Gyro::offsetCompensation::Z_COMPENSATION}; ///< Z轴角速度零漂补偿, 单位: rad/s.
	};

	/**
	 * @brief BMI088实例整个生命周期内持续存在的配置属性.
	 */
	struct Attribute
	{
		float gyro_offset_x{}; ///< X轴角速度零漂补偿, 单位: rad/s.
		float gyro_offset_y{}; ///< Y轴角速度零漂补偿, 单位: rad/s.
		float gyro_offset_z{}; ///< Z轴角速度零漂补偿, 单位: rad/s.
	};

	/**
	 * @brief BMI088最近一次采样输出.
	 */
	struct Output
	{
		float x_accel{};	 ///< X 轴加速度, 单位: m/s^2
		float y_accel{};	 ///< Y 轴加速度, 单位: m/s^2
		float z_accel{};	 ///< Z 轴加速度, 单位: m/s^2
		float x_gyro{};		 ///< X 轴角速度, 单位: rad/s
		float y_gyro{};		 ///< Y 轴角速度, 单位: rad/s
		float z_gyro{};		 ///< Z 轴角速度, 单位: rad/s
		float temperature{}; ///< 温度, 单位: degC
	};

	/**
	 * @brief BMI088底层依赖和原始采样状态.
	 */
	struct Dependency
	{
		// 两个 SPI Attribute，共用同一路 SPI 但不同的 CS 引脚
		spiType *accel_spi{};
		spiType *gyro_spi{};

		int16_t origin_accel_x{};
		int16_t origin_accel_y{};
		int16_t origin_accel_z{};

		int16_t origin_gyro_x{};
		int16_t origin_gyro_y{};
		int16_t origin_gyro_z{};

		int16_t origin_temperature{};
	};

	/**
	 * @brief BMI088当前启用的量程、灵敏度和初始化寄存器表.
	 */
	struct Protocol
	{
		/* 当前激活的量程及其换算系数, 改量程时只改这里，寄存器值和灵敏度同步更新 */
		static constexpr auto ACTIVE_ACCEL_RANGE	   = Accel::Range::G_6;			  ///< 写入 RANGE 寄存器的值
		static constexpr auto ACTIVE_ACCEL_SENSITIVITY = Accel::Sensitivity::G_6;	  ///< 对应量程的灵敏度系数
		static constexpr auto ACTIVE_GYRO_RANGE		   = Gyro::Range::DPS_2000;		  ///< 写入 RANGE 寄存器的值
		static constexpr auto ACTIVE_GYRO_SENSITIVITY  = Gyro::Sensitivity::DPS_2000; ///< 对应量程的灵敏度系数

		static constexpr uint8_t Accel_Register_ConfigurationData_ErrorStatus[Accel::WRITE_REG_NUM][3] =
			{
				/* Turn on accelerometer */
				{Accel::Reg::PWR_CTRL, static_cast<uint8_t>(Accel::PowerSwitch::ON), static_cast<uint8_t>(Error::Acc_Pwr_Ctrl_Error)},

				/* Set accelerometer active mode */
				{Accel::Reg::PWR_CONF, static_cast<uint8_t>(Accel::PowerMode::Active), static_cast<uint8_t>(Error::Acc_Pwr_Conf_Error)},

				/* Acceleration Configuration */
				{Accel::Reg::CONF, static_cast<uint8_t>(Accel::Bandwidth::Normal_LowDelay) | static_cast<uint8_t>(Accel::ODR::Hz_1600) | Accel::CONF_MUST_SET, static_cast<uint8_t>(Error::Acc_Conf_Error)},

				/* Acceleration setting range */
				{Accel::Reg::RANGE, static_cast<uint8_t>(ACTIVE_ACCEL_RANGE), static_cast<uint8_t>(Error::Acc_Range_Error)},

				/* INT1 Configuration input and output pin */
				{Accel::Reg::INT1_IO_CTRL, static_cast<uint8_t>(Accel::IntPinConfig::Output_Enable) | static_cast<uint8_t>(Accel::IntPinConfig::PushPull) | static_cast<uint8_t>(Accel::IntPinConfig::ActiveLow), static_cast<uint8_t>(Error::Int1_IO_Ctrl_Error)},

				/* interrupt map pin */
				{Accel::Reg::INT_MAP_DATA, Accel::IntMap::Int1_Drdy, static_cast<uint8_t>(Error::Int_Map_Error)}};

		static constexpr uint8_t Gyro_Register_ConfigurationData_ErrorStatus[Gyro::WRITE_REG_NUM][3] =
			{
				/* Angular rate and resolution */
				{Gyro::Reg::RANGE, static_cast<uint8_t>(ACTIVE_GYRO_RANGE), static_cast<uint8_t>(Error::Gyro_Range_Error)},

				/* Data Transfer Rate and Bandwidth Settings */
				{Gyro::Reg::BANDWIDTH, static_cast<uint8_t>(Gyro::BandwidthODR::ODR_2000_Filter_230) | Gyro::BW_MUST_SET, static_cast<uint8_t>(Error::Gyro_Bandwidth_Error)},

				/* Power Mode Selection Register */
				{Gyro::Reg::LPM1, static_cast<uint8_t>(Gyro::PowerMode::Normal), static_cast<uint8_t>(Error::Gyro_Lpm1_Error)},

				/* Data Interrupt Trigger Register */
				{Gyro::Reg::CTRL, Gyro::Mask::Drdy_Int_En, static_cast<uint8_t>(Error::Gyro_Ctrl_Error)},

				/* Interrupt Pin Trigger Register */
				{Gyro::Reg::INT3_INT4_IO_CONF, Gyro::IntPinConfig::Int3_PushPull | Gyro::IntPinConfig::Int3_ActiveLow, static_cast<uint8_t>(Error::Gyro_Int_Conf_Error)},

				/* interrupt map register */
				{Gyro::Reg::INT3_INT4_IO_MAP, static_cast<uint8_t>(Gyro::IntMap::Int3), static_cast<uint8_t>(Error::Gyro_Int_Map_Error)}};
	};
} // namespace bmi088Config

#endif // BMI088_CONFIG_HPP
