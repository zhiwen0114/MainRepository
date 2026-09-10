#ifndef SPI_CONFIG_HPP
#define SPI_CONFIG_HPP

#include <cstdint>

extern "C"
{
#include "main.h"
#include "spi.h"
}

// HAL SPI句柄类型.
using bspSpiHandleTypeDef = SPI_HandleTypeDef;

// HAL GPIO端口类型.
using bspGpioPort = GPIO_TypeDef;

namespace spiConfig
{
	/**
	 * @brief SPI逻辑实例的运行期属性.
	 *
	 * 一个Attribute绑定一路SPI外设和一个CS引脚.
	 * 由Spi::Register()创建, 当前没有对应的释放接口.
	 */
	struct Attribute
	{
		bspSpiHandleTypeDef *spi_handle{}; // 绑定的SPI外设句柄.

		bspGpioPort *cs_port{}; // CS引脚所在GPIO端口.
		uint16_t cs_pin{};		// CS引脚编号.

		// 预留的传输完成回调. 当前同步SPI接口不会调用该回调.
		void (*spi_callback_func)(Attribute *){};

		// 预留的上层模块实例指针. 当前SPI BSP不读取该字段.
		void *module_instance{};
	};

	/**
	 * @brief 注册SPI逻辑实例时使用的静态配置.
	 *
	 * Register()会将全部字段复制到Attribute.
	 * SPI句柄和GPIO端口必须在Attribute生命周期内保持有效.
	 */
	struct Config
	{
		bspSpiHandleTypeDef *spi_handle{}; // 使用的SPI外设句柄.

		bspGpioPort *cs_port{}; // CS引脚所在GPIO端口.
		uint16_t cs_pin{};		// CS引脚编号.

		void (*spi_callback_func)(Attribute *){}; // 预留的传输完成回调.
		void *module_instance{};				  // 预留的上层模块实例指针.
	};
} // namespace spiConfig

// SPI逻辑实例类型.
using spiType = spiConfig::Attribute;

// SPI逻辑实例注册配置类型.
using spiConfigType = spiConfig::Config;

#endif