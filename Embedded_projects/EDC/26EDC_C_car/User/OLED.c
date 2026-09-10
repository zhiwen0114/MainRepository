#include "OLED_Font.h"
#include "OLED.h"
#include "ti_msp_dl_config.h"

#include <stdbool.h>

// MSPM0 I2C1 = OLED_INST, 7-bit 地址 0x3C
#define OLED_i2c      OLED_INST
#define OLED_address  0x3C

/** @brief 单次OLED I2C轮询上限，异常时快速返回，避免拖住10 ms主循环 */
#define OLED_I2C_TIMEOUT_LOOPS       (10000U)

/** @brief OLED故障后等待50个控制周期再恢复，对应约500 ms */
#define OLED_RECOVERY_DELAY_TICKS    (50U)

static bool gOLEDHealthy = true;
static uint8_t gOLEDRecoveryDelayTicks = 0U;

/** @brief OLED通信失败累计值，上电后不清零，供调试器直接观察 */
volatile uint32_t gOLEDCommunicationErrorCount = 0U;

static void OLED_I2C_SetFault(void)
{
    /*
     * 一次传输失败后立即结束当前批次，避免一个字符的多次写操作连续超时。
     * 后续由10 ms主循环中的OLED_Service延时恢复，不再永久冻结屏幕驱动。
     */
    DL_I2C_resetControllerTransfer(OLED_i2c);
    gOLEDHealthy = false;
    gOLEDRecoveryDelayTicks = OLED_RECOVERY_DELAY_TICKS;
    gOLEDCommunicationErrorCount++;
}

static void OLED_I2C_Transmit(uint8_t *data, uint8_t len)
{
    uint32_t timeout = OLED_I2C_TIMEOUT_LOOPS;
    const uint32_t errorInterrupt = DL_I2C_INTERRUPT_CONTROLLER_NACK |
                                    DL_I2C_INTERRUPT_CONTROLLER_ARBITRATION_LOST;

    if (!gOLEDHealthy) {
        return;
    }

    while ((DL_I2C_getControllerStatus(OLED_i2c) &
            DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) {
        if (--timeout == 0U) {
            OLED_I2C_SetFault();
            return;
        }
    }

    DL_I2C_flushControllerTXFIFO(OLED_i2c);
    DL_I2C_clearInterruptStatus(OLED_i2c,
        DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | errorInterrupt);
    if (DL_I2C_fillControllerTXFIFO(OLED_i2c, data, len) != len) {
        OLED_I2C_SetFault();
        return;
    }

    DL_I2C_startControllerTransfer(OLED_i2c, OLED_address,
        DL_I2C_CONTROLLER_DIRECTION_TX, len);

    timeout = OLED_I2C_TIMEOUT_LOOPS;
    while (timeout-- > 0U) {
        uint32_t interruptStatus = DL_I2C_getRawInterruptStatus(OLED_i2c,
            DL_I2C_INTERRUPT_CONTROLLER_TX_DONE | errorInterrupt);

        if ((interruptStatus & errorInterrupt) != 0U ||
            (DL_I2C_getControllerStatus(OLED_i2c) &
             DL_I2C_CONTROLLER_STATUS_ERROR) != 0U) {
            DL_I2C_clearInterruptStatus(OLED_i2c, errorInterrupt);
            OLED_I2C_SetFault();
            return;
        }

        if ((interruptStatus & DL_I2C_INTERRUPT_CONTROLLER_TX_DONE) != 0U) {
            DL_I2C_clearInterruptStatus(
                OLED_i2c, DL_I2C_INTERRUPT_CONTROLLER_TX_DONE);
            return;
        }
    }

    OLED_I2C_SetFault();
}

//OLED写命令
void OLED_WriteCommand(uint8_t Command)
{
    uint8_t temp[2] = {0x00, Command};
    OLED_I2C_Transmit(temp, 2);
}

//OLED写数据
void OLED_WriteData(uint8_t Data)
{
    uint8_t temp[2] = {0x40, Data};
    OLED_I2C_Transmit(temp, 2);
}


//OELD初始化
void OLED_Init(void)
{
	gOLEDHealthy = true;
	gOLEDRecoveryDelayTicks = 0U;
    // I2C 端口由 SYSCFG_DL_init() 初始化, 无需额外调用
	DL_I2C_enableController(OLED_i2c);

    
	OLED_WriteCommand(0xAE);	//关闭显示
	
	OLED_WriteCommand(0xD5);	//设置显示时钟分频比/振荡器频率
	OLED_WriteCommand(0x80);
	
	OLED_WriteCommand(0xA8);	//设置多路复用率
	OLED_WriteCommand(0x3F);
	
	OLED_WriteCommand(0xD3);	//设置显示偏移
	OLED_WriteCommand(0x00);
	
	OLED_WriteCommand(0x40);	//设置显示开始行
	
	OLED_WriteCommand(0xA1);	//设置左右方向，0xA1正常 0xA0左右反置
	
	OLED_WriteCommand(0xC8);	//设置上下方向，0xC8正常 0xC0上下反置

	OLED_WriteCommand(0xDA);	//设置COM引脚硬件配置
	OLED_WriteCommand(0x12);
	
	OLED_WriteCommand(0x81);	//设置对比度控制
	OLED_WriteCommand(0xCF);

	OLED_WriteCommand(0xD9);	//设置预充电周期
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB);	//设置VCOMH取消选择级别
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4);	//设置整个显示打开/关闭

	OLED_WriteCommand(0xA6);	//设置正常/倒转显示

	OLED_WriteCommand(0x8D);	//设置充电泵
	OLED_WriteCommand(0x14);

	OLED_WriteCommand(0xAF);	//开启显示
		
}

/**
 * @brief 每10 ms执行一次OLED故障恢复服务
 * @note 正常状态只做一次布尔判断；故障后等待约500 ms再重新配置I2C和OLED。
 */
void OLED_Service(void)
{
    if (gOLEDHealthy) {
        return;
    }

    if (gOLEDRecoveryDelayTicks > 0U) {
        gOLEDRecoveryDelayTicks--;
        return;
    }

    /*
     * 重新写入SysConfig生成的I2C配置，再重发OLED初始化命令。
     * 如果总线仍异常，OLED_Init中的首个失败会再次进入延时恢复状态。
     */
    DL_I2C_disableController(OLED_i2c);
    SYSCFG_DL_OLED_init();
    OLED_Init();
}

//设置光标位置
void OLED_SetCursor(uint8_t Y, uint8_t X)
{
	OLED_WriteCommand(0xB0 | Y);					//设置Y位置
	OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4));	//设置X位置高4位
	OLED_WriteCommand(0x00 | (X & 0x0F));			//设置X位置低4位
}

//OLED清屏
void OLED_Clear(void)
{
	uint8_t i,j;
	for(i = 0;i < 8;i++)
	{
		OLED_SetCursor(i,0);
		for(j = 0;j < 128;j++)
		{
			OLED_WriteData(0x00);
		}
	}
}


void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{      	
	uint8_t i;
	OLED_SetCursor((Line - 1) * 2, (Column - 1) * 8);		//设置光标位置在上半部分
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(OLED_F8x16[Char - ' '][i]);			//显示上半部分内容
	}
	OLED_SetCursor((Line - 1) * 2 + 1, (Column - 1) * 8);	//设置光标位置在下半部分
	for (i = 0; i < 8; i++)
	{
		OLED_WriteData(OLED_F8x16[Char - ' '][i + 8]);		//显示下半部分内容
	}
}

/**
  * @brief  OLED显示字符串
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  String 要显示的字符串，范围：ASCII可见字符
  * @retval 无
  */
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		OLED_ShowChar(Line, Column + i, String[i]);
	}
}

/**
  * @brief  OLED次方函数
  * @retval 返回值等于X的Y次方
  */
uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

/**
  * @brief  OLED显示数字（十进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~4294967295
  * @param  Length 要显示数字的长度，范围：1~10
  * @retval 无
  */
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)							
	{
		OLED_ShowChar(Line, Column + i, Number / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * @brief  OLED显示数字（十进制，带符号数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：-2147483648~2147483647
  * @param  Length 要显示数字的长度，范围：1~10
  * @retval 无
  */
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
	uint8_t i;
	uint32_t Number1;
	if (Number >= 0)
	{
		OLED_ShowChar(Line, Column, '+');
		Number1 = Number;
	}
	else
	{
		OLED_ShowChar(Line, Column, '-');
		Number1 = -Number;
	}
	for (i = 0; i < Length; i++)							
	{
		OLED_ShowChar(Line, Column + i + 1, Number1 / OLED_Pow(10, Length - i - 1) % 10 + '0');
	}
}

/**
  * @brief  OLED显示数字（十六进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~0xFFFFFFFF
  * @param  Length 要显示数字的长度，范围：1~8
  * @retval 无
  */
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i, SingleNumber;
	for (i = 0; i < Length; i++)							
	{
		SingleNumber = Number / OLED_Pow(16, Length - i - 1) % 16;
		if (SingleNumber < 10)
		{
			OLED_ShowChar(Line, Column + i, SingleNumber + '0');
		}
		else
		{
			OLED_ShowChar(Line, Column + i, SingleNumber - 10 + 'A');
		}
	}
}

/**
  * @brief  OLED显示数字（二进制，正数）
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字，范围：0~1111 1111 1111 1111
  * @param  Length 要显示数字的长度，范围：1~16
  * @retval 无
  */
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)							
	{
		OLED_ShowChar(Line, Column + i, Number / OLED_Pow(2, Length - i - 1) % 2 + '0');
	}
}


/**
  * @brief  OLED显示带符号小数
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字
  * @param  ZhengLength 整数部分长度
  * @param  XiaoLength 小数部分长度
  */
void OLED_ShowSignedFloat(uint8_t Line, uint8_t Column, float Number, uint8_t ZhengLength,uint8_t XiaoLength)
{
	uint8_t k;
	OLED_ShowSignedNum(Line, Column, (int32_t)Number,ZhengLength);
	OLED_ShowChar(Line, Column + ZhengLength +1, '.');
	float temp = (Number - (int32_t)Number);
	uint32_t wei = 1;
	for(k = 0;k < XiaoLength;k++)
	{
		wei *= 10;
	}
	temp *= wei;

	if(temp < 0)
	{
		temp *= -1;
	}
	OLED_ShowNum(Line,  Column + ZhengLength +2,(uint32_t)temp, XiaoLength);

}  


/**
  * @brief  OLED显示无符号小数
  * @param  Line 起始行位置，范围：1~4
  * @param  Column 起始列位置，范围：1~16
  * @param  Number 要显示的数字
  * @param  ZhengLength 整数部分长度
  * @param  XiaoLength 小数部分长度
  */
void OLED_ShowFloat(uint8_t Line, uint8_t Column, float Number, uint8_t ZhengLength,uint8_t XiaoLength)
{
	uint8_t k;
	OLED_ShowNum(Line, Column, (int32_t)Number,ZhengLength);
	OLED_ShowChar(Line, Column + ZhengLength, '.');
	float temp = (Number - (int32_t)Number);
	uint32_t wei = 1;
	for(k = 0;k < XiaoLength;k++)
	{
		wei *= 10;
	}
	temp *= wei;
	
	if(temp < 0)
	{
		temp *= -1;
	}
	OLED_ShowNum(Line,  Column + ZhengLength +1,(uint32_t)temp, XiaoLength);

}  

