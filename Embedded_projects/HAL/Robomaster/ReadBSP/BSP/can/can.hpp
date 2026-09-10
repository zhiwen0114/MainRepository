#ifndef CAN_HPP
#define CAN_HPP

#include <array>
#include <cstdint>
#include <cstring>

#include "canConfig.hpp"

extern "C"
{
#include "fdcan.h"
}

template<typename canType>
class Can
{
private:
	using canAttributeType	= typename canType::Attribute;	// 模板参数的实例属性类型.
	using canConfigType		= typename canType::Config;		// 模板参数的注册配置类型.
	using canDependencyType = typename canType::Dependency; // 模板参数的运行依赖类型.
	using canInputType		= typename canType::Input;		// 模板参数的运行输入类型.
	using canOutputType		= typename canType::Output;		// 模板参数的运行输出类型.

	// 单个逻辑 CAN 实例的全部运行对象.
	struct Instance
	{
		canAttributeType attribute{};	// 注册配置的持久属性.
		canDependencyType dependency{}; // 底层 FDCAN 依赖和发送头.
		canOutputType output{};			// 运行时接收输出.
	};

	// 每路 FDCAN 的静态注册表, FilterIndex 直接对应表下标.
	static inline std::array<Instance, canType::MAX_FILTER_AMOUNT> _can1_instance_table{};
	static inline std::array<Instance, canType::MAX_FILTER_AMOUNT> _can2_instance_table{};
	static inline std::array<Instance, canType::MAX_FILTER_AMOUNT> _can3_instance_table{};
	static inline std::array<uint8_t, 3> _can_instance_amount{}; // 每路 CAN 已注册实例数.

	/**
	 * @brief 将实际字节长度转换成合法 DLC 编码.
	 * @param data_length 实际数据长度.
	 * @return 对应 HAL DLC 编码.
	 */
	static uint32_t _dlcDataLengthToCode(const uint8_t data_length)
	{
		// Classic CAN 的 0 至 8 字节长度与 HAL DLC 编码数值相同.
		if (data_length <= 8)
			return data_length;

		// FDCAN 的非线性 DLC 只能表示以下长度.
		// 9 至 12 字节会按 12 字节帧发送, 其余区间同理.
		if (data_length <= 12)
			return FDCAN_DLC_BYTES_12;
		if (data_length <= 16)
			return FDCAN_DLC_BYTES_16;
		if (data_length <= 20)
			return FDCAN_DLC_BYTES_20;
		if (data_length <= 24)
			return FDCAN_DLC_BYTES_24;
		if (data_length <= 32)
			return FDCAN_DLC_BYTES_32;
		if (data_length <= 48)
			return FDCAN_DLC_BYTES_48;
		if (data_length <= 64)
			return FDCAN_DLC_BYTES_64;

		// 发送长度超出 FDCAN 单帧上限, 禁止生成非法 DLC.
		Error_Handler();
		return FDCAN_DLC_BYTES_0;
	}

	/**
	 * @brief 将 DLC 编码转换成真实数据长度.
	 * @param data_length_code HAL DLC 编码.
	 * @return 对应实际数据长度.
	 */
	static uint8_t _dlcCodeToDataLength(const uint32_t data_length_code)
	{
		switch (data_length_code)
		{
			case FDCAN_DLC_BYTES_0:
				return 0;
			case FDCAN_DLC_BYTES_1:
				return 1;
			case FDCAN_DLC_BYTES_2:
				return 2;
			case FDCAN_DLC_BYTES_3:
				return 3;
			case FDCAN_DLC_BYTES_4:
				return 4;
			case FDCAN_DLC_BYTES_5:
				return 5;
			case FDCAN_DLC_BYTES_6:
				return 6;
			case FDCAN_DLC_BYTES_7:
				return 7;
			case FDCAN_DLC_BYTES_8:
				return 8;
			case FDCAN_DLC_BYTES_12:
				return 12;
			case FDCAN_DLC_BYTES_16:
				return 16;
			case FDCAN_DLC_BYTES_20:
				return 20;
			case FDCAN_DLC_BYTES_24:
				return 24;
			case FDCAN_DLC_BYTES_32:
				return 32;
			case FDCAN_DLC_BYTES_48:
				return 48;
			case FDCAN_DLC_BYTES_64:
				return 64;

			// HAL 返回未定义 DLC 时, 不能继续按未知长度复制数据.
			default:
				Error_Handler();
				return 0;
		}
	}

	/**
	 * @brief 通过 Attribute 指针查找对应的完整运行实例.
	 * @param attribute_instance 已注册 Attribute 指针.
	 * @return 对应的静态运行实例, 查找失败返回 nullptr.
	 */
	static const Instance *_getInstance(const canAttributeType *attribute_instance)
	{
		// 仅遍历实际已注册数量, 不读取注册表空槽位.
		for (uint8_t i = 0; i < _can_instance_amount[0]; i++)
		{
			if (&_can1_instance_table[i].attribute == attribute_instance)
				return &_can1_instance_table[i];
		}

		for (uint8_t i = 0; i < _can_instance_amount[1]; i++)
		{
			if (&_can2_instance_table[i].attribute == attribute_instance)
				return &_can2_instance_table[i];
		}

		for (uint8_t i = 0; i < _can_instance_amount[2]; i++)
		{
			if (&_can3_instance_table[i].attribute == attribute_instance)
				return &_can3_instance_table[i];
		}

		// 外部传入非本 BSP 注册的 Attribute 指针.
		Error_Handler();
		return nullptr;
	}

	/**
	 * @brief 配置一个硬件 filter（Mask 精确匹配模式）.
	 * @param config_instance 用户配置, 内含 rx_id 和 FIFO 选择.
	 * @param filter_index 当前 CAN 外设已用 filter 数, 直接当 FilterIndex.
	 * @return HAL_OK / HAL_ERROR.
	 * @note FilterID2 = 0x7FF 表示全掩码, 只收跟 FilterID1 完全相同的 ID.
	 */
	static HAL_StatusTypeDef _configFilter(const canConfigType &config_instance, const uint8_t filter_index)
	{
		bspCanFilterTypeDef can_filter_config_instance = {
			.IdType			  = FDCAN_STANDARD_ID, // 标准 11 位 ID.
			.FilterIndex	  = filter_index,	   // 硬件 slot 号, 从 0 递增.
			.FilterType		  = FDCAN_FILTER_MASK, // mask 模式.
			.FilterConfig	  = 0,
			.FilterID1		  = config_instance.rx_id, // 精确匹配这个 ID.
			.FilterID2		  = 0x7FF,				   // 全掩码, 必须跟 FilterID1 完全一致.
			.RxBufferIndex	  = 0,
			.IsCalibrationMsg = 0,
		};

		switch (config_instance.use_fifo) // 进 FIFO0 还是 FIFO1.
		{
			case canConfig::fifo::CAN_RX_FIFO0:
				can_filter_config_instance.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
				break;

			case canConfig::fifo::CAN_RX_FIFO1:
				can_filter_config_instance.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
				break;

			default:
				Error_Handler();
		}

		return HAL_FDCAN_ConfigFilter(config_instance.can_handle, &can_filter_config_instance);
	}

	/**
	 * @brief 打开 FIFO 中断 + 启动 CAN 外设.
	 * @param can_handle_instance hfdcan1/2/3 的指针.
	 * @return HAL_OK / HAL_ERROR.
	 * @note 根据 RxFifo0ElmtsNbr / RxFifo1ElmtsNbr 按需开中断.
	 *       FIFO0 和 FIFO1 用两个独立 if, 不能用 else if.
	 */
	static HAL_StatusTypeDef _enable(bspCanHandleTypeDef *can_handle_instance)
	{
		// FIFO0 有深度才开中断.
		if (can_handle_instance->Init.RxFifo0ElmtsNbr > 0)
		{
			if (HAL_FDCAN_ActivateNotification(can_handle_instance,
											   static_cast<uint32_t>(canConfig::interruptType::CAN_FIFO0_IT_TYPE),
											   0) != HAL_OK)
				return HAL_ERROR;
		}

		// 不能使用 else if, 会导致不能同时开 FIFO0 + FIFO1 中断.
		if (can_handle_instance->Init.RxFifo1ElmtsNbr > 0)
		{
			if (HAL_FDCAN_ActivateNotification(can_handle_instance,
											   static_cast<uint32_t>(canConfig::interruptType::CAN_FIFO1_IT_TYPE),
											   0) != HAL_OK)
				return HAL_ERROR;
		}

		// 启动 CAN 外设. 同一路外设仅在首个逻辑实例注册时启动一次.
		return HAL_FDCAN_Start(can_handle_instance);
	}

	/**
	 * @brief 用注册配置初始化静态实例表项.
	 * @param instance 待初始化的实例表项.
	 * @param config_instance 用户注册配置.
	 */
	static void _initInstance(Instance *instance, const canConfigType &config_instance)
	{
		// 清除该静态表项的上次运行状态.
		*instance = Instance{};

		// Attribute 保存 Config 中需要持续使用的配置和上层关联.
		instance->attribute.tx_id			  = config_instance.tx_id;
		instance->attribute.rx_id			  = config_instance.rx_id;
		instance->attribute.use_fifo		  = config_instance.use_fifo;
		instance->attribute.can_callback_func = config_instance.can_callback_func;
		instance->attribute.module_instance	  = config_instance.module_instance;

		// Dependency 保存发送和接收流程反复使用的 HAL 对象.
		instance->dependency.can_handle			  = config_instance.can_handle;
		instance->dependency.tx_header.Identifier = config_instance.tx_id;

		// 仅 FD+BRS 模式打开位速率切换. Classic 和 FD 无 BRS 均保持关闭.
		instance->dependency.tx_header.BitRateSwitch =
			(config_instance.can_handle->Init.FrameFormat == FDCAN_FRAME_FD_BRS) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;

		// 初始化为 8 字节 DLC. Transmit() 会在局部发送头中按实际发送长度更新.
		instance->dependency.tx_header.DataLength		   = FDCAN_DLC_BYTES_8;
		instance->dependency.tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
		instance->dependency.tx_header.FDFormat			   = canType::FD_FORMAT;
		instance->dependency.tx_header.IdType			   = FDCAN_STANDARD_ID;
		instance->dependency.tx_header.MessageMarker	   = 0;
		instance->dependency.tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
		instance->dependency.tx_header.TxFrameType		   = FDCAN_DATA_FRAME;
	}

public:
	Can() = default;

	~Can() = default;

	/**
	 * @brief 注册一个 CAN/FDCAN 逻辑实例.
	 * @note 按 hfdcan1/2/3 分流, 每路有自己的注册表.
	 *       先写表再开中断, 防止 ISR 查不到实例.
	 * @param config_instance 用户配置, 包含 handle, ID, 回调和 FIFO 选择.
	 * @return 指向新创建 Attribute 的指针.
	 * @retval nullptr 不会返回, 失败直接 Error_Handler().
	 * @warning module_instance 必须唯一, 重复注册会触发 Error_Handler().
	 */
	static canAttributeType *Register(const canConfigType &config_instance)
	{
		// CAN 句柄和上层模块实例是注册及 ISR 回调分发的必要依赖.
		if (config_instance.can_handle == nullptr || config_instance.module_instance == nullptr)
			Error_Handler();

		// 禁止将 classicCan 注册到 FD 外设, 或将 Fdcan 注册到 Classic 外设.
		if constexpr (canType::IS_CLASSIC)
		{
			if (config_instance.can_handle->Init.FrameFormat != FDCAN_FRAME_CLASSIC)
				Error_Handler();
		}
		else
		{
			if (config_instance.can_handle->Init.FrameFormat != FDCAN_FRAME_FD_NO_BRS &&
				config_instance.can_handle->Init.FrameFormat != FDCAN_FRAME_FD_BRS)
				Error_Handler();
		}

		std::array<Instance, canType::MAX_FILTER_AMOUNT> *instance_table{};
		uint8_t *instance_amount{};

		// 按 FDCAN 句柄直接选择对应的静态注册表.
		if (config_instance.can_handle == &hfdcan1)
		{
			instance_table	= &_can1_instance_table;
			instance_amount = &_can_instance_amount[0];
		}
		else if (config_instance.can_handle == &hfdcan2)
		{
			instance_table	= &_can2_instance_table;
			instance_amount = &_can_instance_amount[1];
		}
		else if (config_instance.can_handle == &hfdcan3)
		{
			instance_table	= &_can3_instance_table;
			instance_amount = &_can_instance_amount[2];
		}
		else
		{
			Error_Handler();
			return nullptr;
		}

		// 检查 BSP 静态表容量和 CubeMX 分配的标准滤波器容量.
		if (*instance_amount >= instance_table->size() ||
			*instance_amount >= config_instance.can_handle->Init.StdFiltersNbr)
			Error_Handler();

		// 同一上层模块只能注册一个 CAN/FDCAN 实例.
		for (uint8_t i = 0; i < *instance_amount; i++)
		{
			if ((*instance_table)[i].attribute.module_instance == config_instance.module_instance)
				Error_Handler(); // 重复注册.
		}

		// 第一个实例负责启动底层 FDCAN. 后续实例只增加滤波器.
		const bool is_first_instance = *instance_amount == 0;
		auto *instance				 = &(*instance_table)[*instance_amount];

		_initInstance(instance, config_instance);

		// 先写入注册表, 后开中断. 确保启动后的 ISR 能定位当前实例.
		const uint8_t filter_index = (*instance_amount)++;

		// 不论 CAN 外设是否已启动, 每个 module_instance 都要配置专属 filter.
		if (_configFilter(config_instance, filter_index) != HAL_OK)
			Error_Handler();

		// 首次注册时启动 CAN 外设, 包括开启 FIFO 中断和使能外设.
		if (is_first_instance && _enable(config_instance.can_handle) != HAL_OK)
			Error_Handler();

		return &instance->attribute;
	}

	/**
	 * @brief 使用外部 Input 发送一帧 CAN/FDCAN 数据.
	 * @param attribute_instance 要发送的实例.
	 * @param input_instance 本次发送的外部数据输入.
	 * @return HAL_OK 成功, HAL_ERROR 或 HAL_BUSY 失败.
	 *
	 * @note HAL 在函数内同步复制数据到 FDCAN Message RAM.
	 *       input_instance 只需在本函数执行期间保持有效.
	 */
	static HAL_StatusTypeDef Transmit(const canAttributeType *attribute_instance,
									  const canInputType &input_instance)
	{
		// 空帧和超过当前 CAN 类型单帧上限的数据均不允许发送.
		if (attribute_instance == nullptr || input_instance.tx_len == 0 ||
			input_instance.tx_len > canType::DATA_SIZE)
			Error_Handler();

		const auto *instance = _getInstance(attribute_instance);
		if (instance == nullptr || instance->dependency.can_handle == nullptr)
			return HAL_ERROR;

		// 局部缓冲区保证 FDCAN DLC 向上取整后的补齐字节为 0.
		std::array<uint8_t, canType::DATA_SIZE> tx_buffer{};
		std::memcpy(tx_buffer.data(),
					input_instance.tx_buffer.data(),
					input_instance.tx_len);

		// DataLength 是本次发送状态, 不修改实例长期保存的发送头.
		auto tx_header		 = instance->dependency.tx_header;
		tx_header.DataLength = _dlcDataLengthToCode(input_instance.tx_len);

		// 同一 FDCAN 的 TXFQS 查询、Message RAM 写入和 TXBAR 触发不可交叉.
		const uint32_t primask = __get_PRIMASK();

		__disable_irq();

		const HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(instance->dependency.can_handle,
																	   &tx_header,
																	   tx_buffer.data());

		__set_PRIMASK(primask);

		return status;
	}

	/**
	 * @brief 获取实例当前接收输出.
	 * @param attribute_instance 已注册 Attribute 指针.
	 * @return 最近一次接收输出的只读引用.
	 * @note Attribute 不保存 Output. 上层回调通过本接口读取本次接收数据.
	 * @warning attribute_instance 必须指向已注册实例, 否则调用 Error_Handler().
	 */
	[[nodiscard]] static const canOutputType &Receive(const canAttributeType *attribute_instance)
	{
		if (attribute_instance == nullptr)
			Error_Handler();

		const auto *instance = _getInstance(attribute_instance);

		return instance->output;
	}

	/**
	 * @brief 中断入口, 根据 hfdcan 选注册表并处理对应 FIFO.
	 * @param can_handle_instance 当前哪个 CAN 进入了中断.
	 * @param fifox 数据进入了哪个 FIFO.
	 * @note can.cpp 根据 CubeMX 的 FrameFormat 分发到 classicCan 或 Fdcan.
	 *       保持"更新 Output, 执行上层回调"的既有顺序.
	 */
	static void fifoxCallBack(bspCanHandleTypeDef *can_handle_instance, const uint32_t fifox)
	{
		std::array<Instance, canType::MAX_FILTER_AMOUNT> *instance_table{};
		uint8_t instance_amount{};

		// 按触发中断的 FDCAN 句柄直接选择对应的静态注册表.
		if (can_handle_instance == &hfdcan1)
		{
			instance_table	= &_can1_instance_table;
			instance_amount = _can_instance_amount[0];
		}
		else if (can_handle_instance == &hfdcan2)
		{
			instance_table	= &_can2_instance_table;
			instance_amount = _can_instance_amount[1];
		}
		else if (can_handle_instance == &hfdcan3)
		{
			instance_table	= &_can3_instance_table;
			instance_amount = _can_instance_amount[2];
		}
		else
			return;

		// 接收缓冲区仅在本函数内使用. HAL 会先将硬件 Message RAM 数据复制到这里.
		std::array<uint8_t, canType::DATA_SIZE> rx_data_buffer{};
		bspCanRxHeaderTypeDef can_rx_header_instance{};

		if (HAL_FDCAN_GetRxMessage(can_handle_instance,
								   fifox,
								   &can_rx_header_instance,
								   rx_data_buffer.data()) != HAL_OK)
			return;

		// FilterIndex 与同一路静态注册表下标一一对应.
		const uint32_t filter_index = can_rx_header_instance.FilterIndex;
		if (filter_index >= instance_amount)
			return;

		auto &instance		 = (*instance_table)[filter_index];
		const uint8_t rx_len = _dlcCodeToDataLength(can_rx_header_instance.DataLength);

		// 防止帧格式和模板类型不匹配时向 Output 缓冲区越界复制.
		if (rx_len > canType::DATA_SIZE)
			Error_Handler();

		// 先更新 Output. 上层回调可通过 Receive() 读取本次完整接收结果.
		instance.output.rx_len = rx_len;
		std::memcpy(instance.output.rx_buffer.data(), rx_data_buffer.data(), rx_len);

		// 保持原有顺序: 数据更新完成后再执行上层回调.
		if (instance.attribute.can_callback_func != nullptr)
			instance.attribute.can_callback_func(&instance.attribute);
	}
};

#endif
