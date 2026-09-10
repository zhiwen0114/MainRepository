#ifndef SPI_HPP
#define SPI_HPP

#include <limits>
#include <new>
#include <span>
#include "spiConfig.hpp"

/**
 * @brief SPI同步收发与片选控制接口.
 *
 * 每个spiType绑定一路SPI外设和一个CS引脚.
 * 收发函数不自动控制CS, 调用方必须在完整事务前后配对调用csSetLow()和csSetHigh().
 */
class Spi
{
public:
    /**
     * @brief 注册一个SPI逻辑实例.
     * @param config_instance SPI外设, CS引脚和上层关联信息.
     * @return 创建成功后的SPI逻辑实例指针.
     * @note 注册时将CS拉高, 保证设备默认未被选中.
     * @note 使用new (std::nothrow)分配. 当前没有释放接口, 实例生命周期持续到系统结束.
     * (std::nothrow)：内存申请失败时，不抛出异常，而是返回 nullptr。
     */

    //传const引用的好处：不拷贝，也不能改
    static spiType *Register(const spiConfigType &config_instance)
    {
        auto *temp = new(std::nothrow) spiType();

        if (temp == nullptr)
            Error_Handler();

        temp->spi_handle = config_instance.spi_handle;
        temp->cs_port = config_instance.cs_port;
        temp->cs_pin = config_instance.cs_pin;
        temp->spi_callback_func = config_instance.spi_callback_func;
        temp->module_instance = config_instance.module_instance;

        HAL_GPIO_WritePin(temp->cs_port, temp->cs_pin, GPIO_PIN_SET);

        return temp;
    }

    /**
     * @brief 以阻塞方式全双工收发数据.
     * @param spi_instance 已注册的SPI逻辑实例.
     * @param tx_data 待发送数据视图.
     * @param rx_data 接收数据视图.
     * @return HAL_SPI_TransmitReceive()的返回状态.
     * @note 不控制CS. 调用方负责保证CS时序以及数据缓冲区有效.
     * @note HAL超时参数固定为10.
     */
    static HAL_StatusTypeDef TransmitReceive(const spiType *spi_instance,
                                             std::span<const uint8_t> tx_data,
                                             std::span<uint8_t> rx_data)
    {
        // HAL_SPI_TransmitReceive 传入的 Size 为uint16类型, 故传入的 tx_data 的 size 不能超过uint16的上限
        if (spi_instance == nullptr ||
            spi_instance->spi_handle == nullptr ||
            tx_data.size() != rx_data.size() ||
            tx_data.size() > std::numeric_limits<uint16_t>::max())
            Error_Handler();

        return HAL_SPI_TransmitReceive(spi_instance->spi_handle,
                                       tx_data.data(),
                                       rx_data.data(),
                                       static_cast<uint16_t>(tx_data.size()),
                                       10);
    }

    /**
     * @brief 以阻塞方式发送数据.
     * @param spi_instance 已注册的SPI逻辑实例.
     * @param tx_data 待发送数据视图.
     * @return HAL_SPI_Transmit()的返回状态.
     * @note 不控制CS. 调用方负责保证CS时序和数据缓冲区有效.
     */
    static HAL_StatusTypeDef Transmit(const spiType *spi_instance,
                                      std::span<const uint8_t> tx_data)
    {
        // HAL_SPI_Transmit 传入的 Size 为uint16类型, 故传入的 tx_data 的 size 不能超过uint16的上限
        if (spi_instance == nullptr ||
            spi_instance->spi_handle == nullptr ||
            tx_data.size() > std::numeric_limits<uint16_t>::max())
            Error_Handler();

        return HAL_SPI_Transmit(spi_instance->spi_handle,
                                tx_data.data(),
                                static_cast<uint16_t>(tx_data.size()),
                                10);
    }

    /**
     * @brief 以阻塞方式接收数据.
     * @param spi_instance 已注册的SPI逻辑实例.
     * @param rx_data 接收数据视图.
     * @return HAL_SPI_Receive()的返回状态.
     * @note 不控制CS. 调用方负责保证CS时序和数据缓冲区有效.
     */
    static HAL_StatusTypeDef Receive(const spiType *spi_instance,
                                     std::span<uint8_t> rx_data)
    {
        // HAL_SPI_Receive 传入的 Size 为uint16类型, 故传入的 tx_data 的 size 不能超过uint16的上限
        if (spi_instance == nullptr ||
            spi_instance->spi_handle == nullptr ||
            rx_data.size() > std::numeric_limits<uint16_t>::max())
            Error_Handler();

        return HAL_SPI_Receive(spi_instance->spi_handle,
                               rx_data.data(),
                               static_cast<uint16_t>(rx_data.size()),
                               10);
    }

    /**
     * @brief 拉低CS, 选中当前SPI设备.
     * @param spi_instance 已注册的SPI逻辑实例.
     * @note 需与csSetHigh()配对调用.
     */
    static void csSetLow(const spiType *spi_instance)
    {
        HAL_GPIO_WritePin(spi_instance->cs_port, spi_instance->cs_pin, GPIO_PIN_RESET);
    }

    /**
     * @brief 拉高CS, 释放当前SPI设备.
     * @param spi_instance 已注册的SPI逻辑实例.
     * @note 事务结束后必须调用, 避免设备持续被选中.
     */
    static void csSetHigh(const spiType *spi_instance)
    {
        HAL_GPIO_WritePin(spi_instance->cs_port, spi_instance->cs_pin, GPIO_PIN_SET);
    }
};

#endif
