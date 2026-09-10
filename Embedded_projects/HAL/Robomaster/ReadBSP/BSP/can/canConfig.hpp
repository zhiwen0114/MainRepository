#ifndef CAN_CONFIG_HPP
#define CAN_CONFIG_HPP

#include <array>
#include <cstdint>

extern "C"
{
#include "main.h"
}

// HAL FDCAN 句柄类型.
using bspCanHandleTypeDef = FDCAN_HandleTypeDef;

// HAL FDCAN 发送头类型.
using bspCanTxHeaderTypeDef = FDCAN_TxHeaderTypeDef;

// HAL FDCAN 接收头类型.
using bspCanRxHeaderTypeDef = FDCAN_RxHeaderTypeDef;

// HAL FDCAN 滤波器类型.
using bspCanFilterTypeDef = FDCAN_FilterTypeDef;

namespace canConfig
{
	// CAN 接收 FIFO 选择.
	enum class fifo : uint32_t
	{
		CAN_RX_FIFO0 = FDCAN_RX_FIFO0,
		CAN_RX_FIFO1 = FDCAN_RX_FIFO1,
	};

	// CAN 接收中断类型.
	enum class interruptType : uint32_t
	{
		CAN_FIFO0_IT_TYPE = FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
		CAN_FIFO1_IT_TYPE = FDCAN_IT_RX_FIFO1_NEW_MESSAGE,
	};

	// ======== 经典 CAN (8字节帧) ========
	struct classicCan
	{
		static constexpr uint8_t DATA_SIZE		   = 8;					// 经典 CAN 单帧最大数据长度.
		static constexpr uint8_t MAX_FILTER_AMOUNT = 16;				// 每路经典 CAN 最大逻辑实例数.
		static constexpr bool IS_CLASSIC		   = true;				// 仅允许注册到 Classic FDCAN 外设.
		static constexpr uint32_t FD_FORMAT		   = FDCAN_CLASSIC_CAN; // HAL 发送头帧格式.

		// 经典 CAN 运行时外部发送输入.
		struct Input
		{
			uint8_t tx_len{};							// 当前待发送数据长度.
			std::array<uint8_t, DATA_SIZE> tx_buffer{}; // 当前待发送数据缓冲区.
		};

		// 经典 CAN 运行时向外部提供的接收输出.
		struct Output
		{
			uint8_t rx_len{};							// 最近一次接收数据长度.
			std::array<uint8_t, DATA_SIZE> rx_buffer{}; // 最近一次接收数据缓冲区.
		};

		// 经典 CAN 注册配置的持久属性.
		struct Attribute
		{
			uint32_t tx_id{}; // 本实例发送 ID.
			uint32_t rx_id{}; // 本实例接收匹配 ID.
			fifo use_fifo{};  // 注册时配置的接收 FIFO.

			void (*can_callback_func)(Attribute *){}; // 收到匹配报文后的回调函数.
			void *module_instance{};				  // 上层模块实例指针.
		};

		// 经典 CAN 运行时反复使用的底层依赖.
		struct Dependency
		{
			bspCanHandleTypeDef *can_handle{}; // 绑定的 HAL FDCAN 句柄.
			bspCanTxHeaderTypeDef tx_header{}; // 重复使用的 HAL 发送头.
		};

		// 经典 CAN 注册配置.
		struct Config
		{
			bspCanHandleTypeDef *can_handle{}; // 使用的 FDCAN 外设.

			uint32_t tx_id{}; // 发送 ID.
			uint32_t rx_id{}; // 接收 ID.

			void (*can_callback_func)(Attribute *){}; // 收到匹配报文后的回调函数.
			void *module_instance{};				  // 上层模块实例, 用于去重和回调关联.

			fifo use_fifo{}; // 接收 FIFO 选择.
		};
	};

	// ======== FDCAN (最大64字节帧) ========
	struct Fdcan
	{
		static constexpr uint8_t DATA_SIZE		   = 64;		   // FDCAN 单帧最大数据长度.
		static constexpr uint8_t MAX_FILTER_AMOUNT = 12;		   // 每路 FDCAN 最大逻辑实例数.
		static constexpr bool IS_CLASSIC		   = false;		   // 仅允许注册到 FD 或 FD+BRS 外设.
		static constexpr uint32_t FD_FORMAT		   = FDCAN_FD_CAN; // HAL 发送头帧格式.

		// FDCAN 运行时外部发送输入.
		struct Input
		{
			uint8_t tx_len{};							// 当前待发送数据长度.
			std::array<uint8_t, DATA_SIZE> tx_buffer{}; // 当前待发送数据缓冲区.
		};

		// FDCAN 运行时向外部提供的接收输出.
		struct Output
		{
			uint8_t rx_len{};							// 最近一次接收数据长度.
			std::array<uint8_t, DATA_SIZE> rx_buffer{}; // 最近一次接收数据缓冲区.
		};

		// FDCAN 注册配置的持久属性.
		struct Attribute
		{
			uint32_t tx_id{}; // 本实例发送 ID.
			uint32_t rx_id{}; // 本实例接收匹配 ID.
			fifo use_fifo{};  // 注册时配置的接收 FIFO.

			void (*can_callback_func)(Attribute *){}; // 收到匹配报文后的回调函数.
			void *module_instance{};				  // 上层模块实例指针.
		};

		// FDCAN 运行时反复使用的底层依赖.
		struct Dependency
		{
			bspCanHandleTypeDef *can_handle{}; // 绑定的 HAL FDCAN 句柄.
			bspCanTxHeaderTypeDef tx_header{}; // 重复使用的 HAL 发送头.
		};

		// FDCAN 注册配置.
		struct Config
		{
			bspCanHandleTypeDef *can_handle{}; // 使用的 FDCAN 外设.

			uint32_t tx_id{}; // 发送 ID.
			uint32_t rx_id{}; // 接收 ID.

			void (*can_callback_func)(Attribute *){}; // 收到匹配报文后的回调函数.
			void *module_instance{};				  // 上层模块实例, 用于去重和回调关联.

			fifo use_fifo{}; // 接收 FIFO 选择.
		};
	};
} // namespace canConfig

using classicCan		   = canConfig::classicCan;
using classicCanType	   = canConfig::classicCan::Attribute;
using classicCanConfigType = canConfig::classicCan::Config;

using Fdcan			  = canConfig::Fdcan;
using fdcanType		  = canConfig::Fdcan::Attribute;
using fdcanConfigType = canConfig::Fdcan::Config;

#endif
