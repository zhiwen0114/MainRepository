#include "leds.h" 
extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_tim2_ch1;

//每一行24个bit代表一个RGB数据
volatile uint16_t RGB_Buf[ LED_COUNT + 1 ][ RGB_COUNT ];  // 最后一组数据为低电平，复位数据。

/*
功能：GRB -> RGB颜色转换
WS2812B的发送顺序为 GRB顺序(高位在前)，需转换将要发送的 RGB(常用) [ 255,255,255 ] -> GRB
Brightness：亮度设置(0~1f)
*/
static void RGB_Color(uint8_t LED_Num,RGB_Color_TypeDef Color,float Brightness){    
    
    Brightness = (Brightness > 1.0f) ? 1.0f : Brightness;
    Brightness = (Brightness < 0.0f) ? 0.0f : Brightness;
    
        // Gamma校正 + 亮度调整
    float gamma = 2.2f;
    uint8_t g_out = (uint8_t)(powf(Color.G / 255.0f, gamma) * Brightness * 255.0f + 0.5f);
    uint8_t r_out = (uint8_t)(powf(Color.R / 255.0f, gamma) * Brightness * 255.0f + 0.5f);
    uint8_t b_out = (uint8_t)(powf(Color.B / 255.0f, gamma) * Brightness * 255.0f + 0.5f);
    
	//颜色转换    
    for(uint8_t i=0;i<24;i++){
        if(i<8)  RGB_Buf[LED_Num][i] = ( g_out ) & (1 << (7 -i)) ? HIGH : LOW;          
            else if(i<16) RGB_Buf[LED_Num][i] = ( r_out ) & (1 << (15 -i)) ? HIGH : LOW;
                else
                    RGB_Buf[LED_Num][i] = ( b_out ) & (1 << (23 -i)) ? HIGH : LOW;    
    }
}

/*
功能：所有LED关闭(清屏)
*/
static void RGB_BLACK_All(void){
    for(uint8_t Led =0;Led<LED_COUNT;Led++)
        RGB_Color(Led,BLACK,0);
}
/*
功能：设置灯带 (连续点亮前N个灯)
Count：要点亮的灯数量 (1-6)
Color：颜色RGB
Brightness：亮度设置(0~1f)
*/
void Led_Single_Color(uint8_t Count, RGB_Color_TypeDef Color, float Brightness)
{
    // 限制点亮数量在有效范围
    if (Count > LED_COUNT) Count = LED_COUNT;

    // 先全部关闭
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        RGB_Color(i, BLACK, 0);
    }

    // 点亮前Count个灯
    for (uint8_t i = 0; i < Count; i++) {
        RGB_Color(i, Color, Brightness);
    }

    // 传输数据
    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：设置灯带 (每个灯不同颜色)
Count：要点亮的灯数量
Color[]：颜色RGB数组
Brightness：亮度设置(0~1f)
*/
void Led_Multiple_Colors(uint8_t Count, RGB_Color_TypeDef Color[], float Brightness)
{
    if (Count > LED_COUNT) Count = LED_COUNT;

    // 先全部关闭
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        RGB_Color(i, BLACK, 0);
    }

    // 设置每个灯的颜色
    for (uint8_t i = 0; i < Count; i++) {
        RGB_Color(i, Color[i], Brightness);
    }

    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：点亮后N个灯
Count：要点亮的灯数量
Color：颜色RGB
Brightness：亮度设置(0~1f)
*/
void Led_Last_N(uint8_t Count, RGB_Color_TypeDef Color, float Brightness)
{
    if (Count > LED_COUNT) Count = LED_COUNT;

    for (uint8_t i = 0; i < LED_COUNT; i++) {
        if (i >= LED_COUNT - Count) {
            RGB_Color(i, Color, Brightness);
        } else {
            RGB_Color(i, BLACK, 0);
        }
    }

    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：点亮指定位置范围的灯
Start：起始位置(0开始)
End：结束位置(包含)
Color：颜色RGB
Brightness：亮度设置(0~1f)
*/
void Led_Range(uint8_t Start, uint8_t End, RGB_Color_TypeDef Color, float Brightness)
{
    if (Start >= LED_COUNT) Start = LED_COUNT - 1;
    if (End >= LED_COUNT) End = LED_COUNT - 1;
    if (Start > End) { uint8_t t = Start; Start = End; End = t; }

    for (uint8_t i = 0; i < LED_COUNT; i++) {
        if (i >= Start && i <= End) {
            RGB_Color(i, Color, Brightness);
        } else {
            RGB_Color(i, BLACK, 0);
        }
    }

    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：间隔点亮(奇数/偶数位置)
Mode：0=偶数位置亮, 1=奇数位置亮
Color：颜色RGB
Brightness：亮度设置(0~1f)
*/
void Led_Alternate(uint8_t Mode, RGB_Color_TypeDef Color, float Brightness)
{
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        if ((i % 2) == Mode) {
            RGB_Color(i, Color, Brightness);
        } else {
            RGB_Color(i, BLACK, 0);
        }
    }

    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：设置闪烁状态（需配合主循环调用）
State：闪烁状态变量指针
Interval：闪烁间隔(毫秒)
Color：闪烁颜色
Brightness：亮度
返回值：当前是否应该亮灯
*/
uint8_t Led_Blink(uint32_t *State, uint16_t Interval, RGB_Color_TypeDef Color, float Brightness)
{
    if (*State >= Interval) {
        *State = 0;
    }
    
    if (*State < Interval / 2) {
        for (uint8_t i = 0; i < LED_COUNT; i++) {
            RGB_Color(i, Color, Brightness);
        }
        HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
        return 1;
    } else {
        RGB_Off();
        return 0;
    }
}

/*
功能：每个灯独立闪烁（需配合主循环调用）
States[]：每个灯的闪烁状态变量数组
Intervals[]：每个灯的闪烁间隔数组(毫秒)
Colors[]：每个灯的颜色数组
Brightness：亮度
*/
void Led_Multiple_Blink(uint32_t States[], uint16_t Intervals[], RGB_Color_TypeDef Colors[], float Brightness)
{
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        if (States[i] >= Intervals[i]) {
            States[i] = 0;
        }
        
        if (States[i] < Intervals[i] / 2) {
            RGB_Color(i, Colors[i], Brightness);
        } else {
            RGB_Color(i, BLACK, 0);
        }
        
        States[i]++;
    }
    
    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：双闪（全部灯同步闪烁）
State：闪烁状态变量指针
Color：闪烁颜色
Brightness：亮度
说明：内部自动计算时序，约500ms一个完整周期
*/
void Led_Double_Blink(uint32_t *State, RGB_Color_TypeDef Color, float Brightness)
{
    // State 高16位存储计数器，低16位存储亮灭状态
    uint16_t counter = (*State >> 16) & 0xFFFF;
    uint16_t light = (*State) & 0xFFFF;
    
    // 每5次调用（约250ms）切换一次亮灭状态
    counter++;
    if (counter >= 5) {
        counter = 0;
        light = !light;
    }
    
    if (light) {
        for (uint8_t i = 0; i < LED_COUNT; i++) {
            RGB_Color(i, Color, Brightness);
        }
    } else {
        for (uint8_t i = 0; i < LED_COUNT; i++) {
            RGB_Color(i, BLACK, 0);
        }
    }
    
    *State = (counter << 16) | light;
    
    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

/*
功能：转向效果（单边依次点亮，由外部条件决定哪边亮）
State：状态变量指针
Side：0=操作前3个灯(位置0,1,2)，1=操作后3个灯(位置3,4,5)
Color：颜色
Brightness：亮度
说明：外部控制Side参数，当前3亮时调用Side=0，后3亮时调用Side=1
*/
void Led_Direction(uint32_t *State, uint8_t Side, RGB_Color_TypeDef Color, float Brightness)
{
    uint8_t counter = *State & 0xFF;  // 低8位：计数器 (0,1,2,3)
    
    // 计算实际灯位置：前三(0,1,2) 或 后三(3,4,5)
    uint8_t start = (Side == 0) ? 0 : 3;
    
    // 清空所有灯
    for (uint8_t i = 0; i < LED_COUNT; i++) {
        RGB_Color(i, BLACK, 0);
    }
    
    // 点亮对应边：counter=1时亮1个，counter=2时亮2个，counter=3时亮3个
    uint8_t count = counter;
    if (count > 3) count = 3;
    
    for (uint8_t i = 0; i < count; i++) {
        RGB_Color(start + i, Color, Brightness);
    }
    
    // 计数器递增：0->1->2->3->0循环
    counter++;
    if (counter >= 4) {
        counter = 0;
    }
    
    *State = counter;
    
    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf, (LED_COUNT + 1) * 24);
}

//清除所有LED颜色(清屏)
void RGB_Off(void){
    RGB_BLACK_All();
    HAL_TIM_PWM_Start_DMA(&htim2, TIM_CHANNEL_1, (uint32_t *)RGB_Buf,(LED_COUNT + 1)*24);
}

// PWM DMA 完成回调函数 停止
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
		if(htim == &htim2)
	{
		HAL_TIM_PWM_Stop_DMA(&htim2, TIM_CHANNEL_1);
         
	}

}
