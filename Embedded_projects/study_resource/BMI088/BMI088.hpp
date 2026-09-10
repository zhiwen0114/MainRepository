#ifndef BMI088_HPP
#define BMI088_HPP

#include <span>

#include "bmi088Config.hpp"
#include "delay.hpp"
#include "spi.hpp"

class BMI088
{
private:
	using Protocol = bmi088Config::Protocol;

	/**
	 * @brief 单个 BMI088 实例的持久对象.
	 */
	struct Instance
	{
		bmi088Config::Attribute attribute{};   // 构造配置的持久属性.
		bmi088Config::Dependency dependency{}; // SPI依赖和原始采样状态.
		bmi088Config::Output output{};		   // 最近一次采样输出.
	};

	Instance _instance{};

	// --- 底层 SPI 收发, 不控制 CS ---
	/**
	 * @brief 完成一次 SPI 单字节收发, 不控制 CS.
	 *
	 * @param attr SPI 实例.
	 * @param tx 待发送字节.
	 * @return 本次接收字节.
	 */
	static uint8_t _readByte(const spiType *attr, const uint8_t tx)
	{
		uint8_t rx{};

		Spi::TransmitReceive(attr,
							 std::span<const uint8_t>{&tx, 1U},
							 std::span<uint8_t>{&rx, 1U});

		return rx;
	}

	// ——— 寄存器操作（不控制 CS） ———
	/**
	 * @brief 写入一个寄存器, 不控制 CS.
	 *
	 * @param attr SPI 实例.
	 * @param reg 寄存器地址.
	 * @param data 待写入数据.
	 */
	static void _writeReg(const spiType *attr, const uint8_t reg, const uint8_t data)
	{
		const uint8_t buf[2] = {reg, data};

		Spi::Transmit(attr, std::span<const uint8_t>{buf});
	}

	// ——— Accel 寄存器操作（带 CS） ———
	/**
	 * @brief 写入加速度计寄存器, 内部控制 CS.
	 *
	 * @param reg 寄存器地址.
	 * @param data 待写入数据.
	 */
	void _accelWriteReg(const uint8_t reg, const uint8_t data) const
	{
		const auto *accel_spi = _instance.dependency.accel_spi;

		Spi::csSetLow(accel_spi);

		_writeReg(accel_spi, reg, data);

		Spi::csSetHigh(accel_spi);
	}

	/**
	 * @brief 读取加速度计寄存器, 内部控制 CS.
	 *
	 * @param reg 寄存器地址.
	 * @return 寄存器数据.
	 */
	[[nodiscard]] uint8_t _accelReadReg(const uint8_t reg) const
	{
		const auto *accel_spi = _instance.dependency.accel_spi;

		Spi::csSetLow(accel_spi);

		_readByte(accel_spi, reg | 0x80); // 发读命令

		_readByte(accel_spi, 0x55); // Accel 多一个 dummy byte

		const uint8_t data = _readByte(accel_spi, 0x55);

		Spi::csSetHigh(accel_spi);

		return data;
	}

	/**
	 * @brief 连续读取加速度计寄存器, 内部控制 CS.
	 *
	 * @param reg 起始寄存器地址.
	 * @param data 接收数据缓冲区.
	 */
	void _accelReadMulti(const uint8_t reg, std::span<uint8_t> data) const
	{
		const auto *accel_spi = _instance.dependency.accel_spi;

		Spi::csSetLow(accel_spi);

		_readByte(accel_spi, reg | 0x80); // 发读命令

		_readByte(accel_spi, 0x55); // Accel dummy byte

		for (auto &byte: data)
			byte = _readByte(accel_spi, 0x55);

		Spi::csSetHigh(accel_spi);
	}

	// ——— Gyro 寄存器操作（带 CS） ———
	/**
	 * @brief 写入陀螺仪寄存器, 内部控制 CS.
	 *
	 * @param reg 寄存器地址.
	 * @param data 待写入数据.
	 */
	void _gyroWriteReg(const uint8_t reg, const uint8_t data) const
	{
		const auto *gyro_spi = _instance.dependency.gyro_spi;

		Spi::csSetLow(gyro_spi);

		_writeReg(gyro_spi, reg, data);

		Spi::csSetHigh(gyro_spi);
	}

	/**
	 * @brief 读取陀螺仪寄存器, 内部控制 CS.
	 *
	 * @param reg 寄存器地址.
	 * @return 寄存器数据.
	 */
	[[nodiscard]] uint8_t _gyroReadReg(const uint8_t reg) const
	{
		const auto *gyro_spi = _instance.dependency.gyro_spi;

		Spi::csSetLow(gyro_spi);

		_readByte(gyro_spi, reg | 0x80);

		const uint8_t data = _readByte(gyro_spi, 0x55); // Gyro 没 dummy byte

		Spi::csSetHigh(gyro_spi);

		return data;
	}

	/**
	 * @brief 连续读取陀螺仪寄存器, 内部控制 CS.
	 *
	 * @param reg 起始寄存器地址.
	 * @param data 接收数据缓冲区.
	 */
	void _gyroReadMulti(const uint8_t reg, std::span<uint8_t> data) const
	{
		const auto *gyro_spi = _instance.dependency.gyro_spi;

		Spi::csSetLow(gyro_spi);

		_readByte(gyro_spi, reg | 0x80); // 发读命令

		for (auto &byte: data)
			byte = _readByte(gyro_spi, 0x55);

		Spi::csSetHigh(gyro_spi);
	}

	/**
	 * @brief 初始化加速度计.
	 *
	 * @return 初始化结果.
	 */
	[[nodiscard]] bmi088Config::Error _accelInit() const
	{
		uint8_t res = 0;

		/* check the communication ------------------------------------------------*/
		/* read the accelerator ID address */
		res = _accelReadReg(bmi088Config::Accel::Reg::CHIP_ID);

		/* waiting 150 us */
		delay::us(bmi088Config::Delay::COM_WAIT_US);

		/* read again */
		res = _accelReadReg(bmi088Config::Accel::Reg::CHIP_ID);

		/* waiting 150 us */
		delay::us(bmi088Config::Delay::COM_WAIT_US);

		/* Accelerator software Reset ------------------------------------------------*/
		/* write 0xB6 to ACC_SOFTRESET (0x7E) to trigger accelerometer soft reset */
		_accelWriteReg(bmi088Config::Accel::Reg::SOFT_RESET, bmi088Config::Accel::SOFT_RESET_CMD);

		/* software reset waiting time, there is 80 ms */
		delay::ms(bmi088Config::Delay::LONG_TIME_MS);

		/* check the communication again ------------------------------------------------*/
		res = _accelReadReg(bmi088Config::Accel::Reg::CHIP_ID);

		delay::us(bmi088Config::Delay::COM_WAIT_US);

		res = _accelReadReg(bmi088Config::Accel::Reg::CHIP_ID);

		delay::us(bmi088Config::Delay::COM_WAIT_US);

		// /* if the value of the 0x00 register is not 0x1E, reset failed */
		if (res != bmi088Config::Accel::CHIP_ID_VALUE)
		{
			return bmi088Config::Error::No_Sensor;
		}

		/* config the accelerator sensor */
		for (uint8_t write_reg_num = 0; write_reg_num < bmi088Config::Accel::WRITE_REG_NUM; write_reg_num++)
		{
			_accelWriteReg(Protocol::Accel_Register_ConfigurationData_ErrorStatus[write_reg_num][0], Protocol::Accel_Register_ConfigurationData_ErrorStatus[write_reg_num][1]);
			/* waiting 150 us */
			delay::us(bmi088Config::Delay::COM_WAIT_US);

			/* read the configuration */
			res = _accelReadReg(Protocol::Accel_Register_ConfigurationData_ErrorStatus[write_reg_num][0]);

			/* waiting 150 us */
			delay::us(bmi088Config::Delay::COM_WAIT_US);

			/* check the configuration and return the specified error */
			if (res != Protocol::Accel_Register_ConfigurationData_ErrorStatus[write_reg_num][1])
			{
				return static_cast<bmi088Config::Error>(Protocol::Accel_Register_ConfigurationData_ErrorStatus[write_reg_num][2]);
			}
		}

		/* no error */
		return bmi088Config::Error::None;
	}

	/**
	 * @brief 初始化陀螺仪.
	 *
	 * @return 初始化结果.
	 */
	[[nodiscard]] bmi088Config::Error _gyroInit() const
	{
		uint8_t res = 0;

		/* check the communication ------------------------------------------------*/
		/* read the gyro ID address */
		res = _gyroReadReg(bmi088Config::Gyro::Reg::CHIP_ID);

		/* waiting 150 us */
		delay::us(bmi088Config::Delay::COM_WAIT_US);

		/* read again */
		res = _gyroReadReg(bmi088Config::Gyro::Reg::CHIP_ID);

		/* waiting 150 us */
		delay::us(bmi088Config::Delay::COM_WAIT_US);

		/* gyro software reset ------------------------------------------------*/
		/* write 0xB6 to the register GYRO_SOFT_RESET that address is 0x14 to reset software */
		_gyroWriteReg(bmi088Config::Gyro::Reg::SOFT_RESET, bmi088Config::Gyro::SOFT_RESET_CMD);

		/* software reset waiting time, there is 80 ms */
		delay::ms(bmi088Config::Delay::LONG_TIME_MS);

		/* check the communication again ------------------------------------------------*/
		res = _gyroReadReg(bmi088Config::Gyro::Reg::CHIP_ID);

		delay::us(bmi088Config::Delay::COM_WAIT_US);

		res = _gyroReadReg(bmi088Config::Gyro::Reg::CHIP_ID);

		delay::us(bmi088Config::Delay::COM_WAIT_US);

		/* if the value of the 0x00 register is not 0x0F, reset failed */
		if (res != bmi088Config::Gyro::CHIP_ID_VALUE)
		{
			return bmi088Config::Error::No_Sensor;
		}

		/* config the gyro sensor */
		for (uint8_t write_reg_num = 0; write_reg_num < bmi088Config::Gyro::WRITE_REG_NUM; write_reg_num++)
		{
			_gyroWriteReg(Protocol::Gyro_Register_ConfigurationData_ErrorStatus[write_reg_num][0], Protocol::Gyro_Register_ConfigurationData_ErrorStatus[write_reg_num][1]);
			/* waiting 150 us */
			delay::us(bmi088Config::Delay::COM_WAIT_US);

			/* read the configuration */
			res = _gyroReadReg(Protocol::Gyro_Register_ConfigurationData_ErrorStatus[write_reg_num][0]);

			/* waiting 150 us */
			delay::us(bmi088Config::Delay::COM_WAIT_US);

			/* check the configuration and return the specified error */
			if (res != Protocol::Gyro_Register_ConfigurationData_ErrorStatus[write_reg_num][1])
			{
				return static_cast<bmi088Config::Error>(Protocol::Gyro_Register_ConfigurationData_ErrorStatus[write_reg_num][2]);
			}
		}

		/* no error */
		return bmi088Config::Error::None;
	}

public:
	// 构造函数，注入两个 SPI Attr
	/**
	 * @brief 构造 BMI088 实例.
	 *
	 * @param config_instance BMI088 配置.
	 */
	explicit BMI088(const bmi088Config::Config &config_instance)
	{
		auto &attribute	 = _instance.attribute;
		auto &dependency = _instance.dependency;

		dependency.accel_spi = config_instance.accel_spi;
		dependency.gyro_spi	 = config_instance.gyro_spi;

		attribute.gyro_offset_x = config_instance.gyro_offset_x;
		attribute.gyro_offset_y = config_instance.gyro_offset_y;
		attribute.gyro_offset_z = config_instance.gyro_offset_z;

		delay::init(TIM2);
	}

	/**
	 * @brief 销毁 BMI088 实例.
	 */
	~BMI088() = default;

	/**
	 * @brief 初始化 BMI088.
	 *
	 * @return HAL_OK 初始化成功.
	 * @return HAL_ERROR 加速度计或陀螺仪初始化失败.
	 */
	[[nodiscard]] HAL_StatusTypeDef Init() const
	{
		/* Initializes the BMI088 */
		if (_accelInit() != bmi088Config::Error::None)
		{
			return HAL_ERROR;
		}
		if (_gyroInit() != bmi088Config::Error::None)
		{
			return HAL_ERROR;
		}

		delay::ms(bmi088Config::Delay::POWER_ON_DEBOUNCE_MS);

		return HAL_OK;
	}

	/**
	 * @brief 更新加速度、角速度和温度采样.
	 */
	void Update()
	{
		auto &dependency	  = _instance.dependency;
		auto &output		  = _instance.output;
		const auto &attribute = _instance.attribute;

		uint8_t buf[8] = {0};

		/* read the accelerator multi data */
		_accelReadMulti(bmi088Config::Accel::Reg::X_L, std::span<uint8_t>{buf}.first(6U));
		dependency.origin_accel_x = static_cast<int16_t>((buf[1] << 8) | buf[0]);
		dependency.origin_accel_y = static_cast<int16_t>((buf[3] << 8) | buf[2]);
		dependency.origin_accel_z = static_cast<int16_t>((buf[5] << 8) | buf[4]);

		/* converts the accelerator data */
		output.x_accel = Protocol::ACTIVE_ACCEL_SENSITIVITY * static_cast<float>(dependency.origin_accel_x);
		output.y_accel = Protocol::ACTIVE_ACCEL_SENSITIVITY * static_cast<float>(dependency.origin_accel_y);
		output.z_accel = Protocol::ACTIVE_ACCEL_SENSITIVITY * static_cast<float>(dependency.origin_accel_z);

		/* read the temperature */
		_accelReadMulti(bmi088Config::Accel::Reg::TEMP_M, std::span<uint8_t>{buf}.first(2U));
		dependency.origin_temperature = static_cast<int16_t>((buf[0] << 3) | (buf[1] >> 5));
		if (dependency.origin_temperature > 1023)
		{
			dependency.origin_temperature -= 2048;
		}

		/* converts the temperature data */
		output.temperature = static_cast<float>(dependency.origin_temperature) *
								 bmi088Config::Accel::Temperature::TEMP_FACTOR +
							 bmi088Config::Accel::Temperature::TEMP_OFFSET;

		/* read the gyro multi data */
		_gyroReadMulti(bmi088Config::Gyro::Reg::CHIP_ID, std::span<uint8_t>{buf});

		/* check the ID */
		if (buf[0] == bmi088Config::Gyro::CHIP_ID_VALUE)
		{
			dependency.origin_gyro_x = static_cast<int16_t>((buf[3] << 8) | buf[2]);
			dependency.origin_gyro_y = static_cast<int16_t>((buf[5] << 8) | buf[4]);
			dependency.origin_gyro_z = static_cast<int16_t>((buf[7] << 8) | buf[6]);
		}

		/* converts the gyro data */
		// 不要被这里的ACTIVE_GYRO_SENSITIVITY所迷惑,这里返回的就是弧度制的角速度
		output.x_gyro = Protocol::ACTIVE_GYRO_SENSITIVITY * static_cast<float>(dependency.origin_gyro_x) - attribute.gyro_offset_x;
		output.y_gyro = Protocol::ACTIVE_GYRO_SENSITIVITY * static_cast<float>(dependency.origin_gyro_y) - attribute.gyro_offset_y;
		output.z_gyro = Protocol::ACTIVE_GYRO_SENSITIVITY * static_cast<float>(dependency.origin_gyro_z) - attribute.gyro_offset_z;
	}

	/**
	 * @brief 获取最近一次 BMI088 采样输出.
	 *
	 * @return 最近一次加速度、角速度和温度输出快照.
	 */
	[[nodiscard]] bmi088Config::Output Receive() const
	{
		return _instance.output;
	}
};

#endif // BMI088_HPP
