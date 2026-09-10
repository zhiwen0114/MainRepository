/* 上拉输入：低=按下，高=松开
   目标：松开沿触发，并且按下/松开都做20ms消抖 */

volatile uint8_t state = 0;        // 0稳定松开 1按下消抖 2稳定按下 3松开消抖
volatile uint8_t count = 0;
volatile uint8_t release_event = 0; // 在中断里置位，主循环里消费

while (1)
{
    if (release_event)
    {
        release_event = 0;
        // 执行动作：松开沿确认后触发
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        switch (state)
        {
        case 0: // 稳定松开，等待按下候选
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET)
            {
                state = 1;
                count = 20;
            }
            break;

        case 1: // 按下消抖
            if (--count == 0)
            {
                state = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_RESET) ? 2 : 0;
            }
            break;

        case 2: // 稳定按下，等待松开候选
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_SET)
            {
                state = 3;
                count = 20;
            }
            break;

        case 3: // 松开消抖
            if (--count == 0)
            {
                if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == GPIO_PIN_SET)
                {
                    state = 0;
                    release_event = 1; // 松开沿确认
                }
                else
                {
                    state = 2; // 抖回去了，仍视为按下
                }
            }
            break;
        }
    }
}