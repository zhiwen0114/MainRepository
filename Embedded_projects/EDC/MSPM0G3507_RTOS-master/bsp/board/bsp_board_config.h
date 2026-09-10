/**
 ******************************************************************************
 * @file    bsp_board_config.h
 * @author  Xun Wei
 * @brief   机器人控制板板级资源配置
 * @note    本文件属于bsp层，用于集中描述与具体控制板有关的引脚、外设模式和速率。
 *          更换控制板时应修改本文件，module与application层接口无需改变。
 ******************************************************************************
 */

#ifndef BSP_BOARD_CONFIG_H
#define BSP_BOARD_CONFIG_H

#include "bsp_spi.h"
#include "bsp_uart.h"

#define BSP_BOARD_INS_SPI_SCK_PIN SPI0_SCK_B18   /**< INS使用的SPI时钟引脚 */
#define BSP_BOARD_INS_SPI_MOSI_PIN SPI0_MOSI_A14 /**< INS使用的SPI主机输出引脚 */
#define BSP_BOARD_INS_SPI_MISO_PIN SPI0_MISO_B19 /**< INS使用的SPI主机输入引脚 */
#define BSP_BOARD_INS_SPI_CS_PIN B25             /**< ICM45686低有效片选引脚 */
#define BSP_BOARD_INS_SPI_MODE BSP_SPI_MODE_0    /**< ICM45686使用SPI Mode 0 */
#define BSP_BOARD_INS_SPI_BAUDRATE_HZ 1000000U   /**< ICM45686 SPI速率，单位Hz */

#define BSP_BOARD_MOTOR_UART_INDEX UART_1       /**< 电机驱动板使用UART1 */
#define BSP_BOARD_MOTOR_UART_BAUDRATE 115200U   /**< 电机驱动板UART波特率，单位bps */
#define BSP_BOARD_MOTOR_UART_TX_PIN UART1_TX_B4 /**< 电机驱动板UART发送引脚B04 */
#define BSP_BOARD_MOTOR_UART_RX_PIN UART1_RX_B5 /**< 电机驱动板UART接收引脚B05 */
#define BSP_BOARD_MOTOR_UART_DMA_CHANNEL 1U     /**< 电机驱动板UART接收使用DMA通道1 */
#define BSP_BOARD_MOTOR_UART_RX_BUFFER_SIZE 32U /**< 电机驱动板UART单个DMA接收块长度，单位byte */

#endif /* BSP_BOARD_CONFIG_H */
