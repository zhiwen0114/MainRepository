/* 状态机消抖代码敲一下 */

  volatile uint8_t Keystate =0;    // 0默认状态 1消抖中 2确认按下
  volatile uint8_t KeyDebCount =0;    //全局变量
  volatile uint8_t LastKeyState = 0;
  volatile uint8_t KeyPressedFlag = 0; // 新增：按键按下事件标志

  #include "stdio.h"
  #include "stdint.h"
  #include "stm32f1xx_hal.h"  // 记得包含你所用系列的HAL库头文件

// 1ms定时器中断回调
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)    // 仅处理TIM2的1ms中断
    {  
        switch (Keystate) 
        {
            case 0: 
                if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET) { // 下降沿触发
                    Keystate = 1;
                    KeyDebCount = 20; // 20ms 消抖设定
                }
                break;
                
            case 1: 
                if (--KeyDebCount == 0) {
                    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET) {
                        Keystate = 2;          // 确认按下
                        KeyPressedFlag = 1;    // 产生按键事件，通知主循环
                    } else {
                        Keystate = 0;          // 误触，退回
                    }
                }
                break;
                
            case 2: 
                if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_SET) { // 等待释放
                    Keystate = 0;
                }
                break;
        }
    }
}

int main(void)
{
    // ... 硬件初始化 (HAL_Init, SystemClock_Config, MX_TIM2_Init 等) ...
    // HAL_TIM_Base_Start_IT(&htim2); // 记得开启定时器中断

    while(1)
    {
        // 主循环只管处理标志位，不怕被其他耗时任务阻塞导致漏判
        if (KeyPressedFlag == 1) 
        {
            KeyPressedFlag = 0; // 手动清零
            
            // 执行按键动作
            printf("Key Pressed!\r\n");
        }
    }
}