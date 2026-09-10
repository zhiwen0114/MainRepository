//
// Created by YZW on 2026/2/2.
//

#include "OLED.h"
#include  "string.h"
#define OLED_ADDRESS 0x78
uint8_t GRAM[8][128];

void OLED_NewFrame() {

    memset(GRAM,0,sizeof(GRAM));
    //memset ∈ string.h  可以遍历数组全部初始化为同一个值

    
    // uint8_t p = 0x40;
    // for (int i=0;i<8;i++) {
    //     HAL_I2C_Master_Transmit(&hi2c1,OLED_ADDRESS,&p,1,HAL_MAX_DELAY);
    //     HAL_I2C_Master_Transmit(&hi2c1,OLED_ADDRESS,GRAM[i],sizeof(*GRAM),HAL_MAX_DELAY);
    // }
}
void OLED_SendCmd(uint8_t cmd) {
    uint8_t sendbuffer[2];
    sendbuffer[0] = 0x00;
    sendbuffer[1] =cmd ;
    HAL_I2C_Master_Transmit(&hi2c1,OLED_ADDRESS,sendbuffer,2,HAL_MAX_DELAY);
}
void OLED_ShowFrame() {
    uint8_t sendbuffer[129];
    sendbuffer[0] = 0x40;
    for (uint8_t i=0;i<8;i++) {
        for (uint8_t j=0;j<128;j++) {
            sendbuffer[j+1] = GRAM[i][j];
        }
        OLED_SendCmd(0xB0+i);
        OLED_SendCmd(0x00);
        OLED_SendCmd(0x10);
        HAL_I2C_Master_Transmit(&hi2c1,OLED_ADDRESS,sendbuffer,sizeof(sendbuffer),HAL_MAX_DELAY);
    }
}
void OLED_Test() {
    OLED_SendCmd(0xB0);
    OLED_SendCmd(0x00);
    OLED_SendCmd(0x10);
    uint8_t sendbuffer[] = {0x40,0xAA};

    HAL_I2C_Master_Transmit(&hi2c1,OLED_ADDRESS,sendbuffer,sizeof(sendbuffer),HAL_MAX_DELAY);

}
void OLED_SetPixel(uint8_t x,uint8_t y) {
    if (x>= 128 || y>=64)  return;
    GRAM[y/8][x] |= (0x01 << y % 8);

}
void OLED_Init(){
    HAL_Delay(100); // 上电延时，确保OLED电源稳定
    OLED_SendCmd(0xAE); // 1. 显示关闭
    OLED_SendCmd(0xD5); // 2. 设置显示时钟分频/振荡频率
    OLED_SendCmd(0x80);
    OLED_SendCmd(0xA8);
    OLED_SendCmd(0x3F); // 64行 (0x3F)
    OLED_SendCmd(0xD3); // 4. 设置显示偏移
    OLED_SendCmd(0x00);
    OLED_SendCmd(0x40);
    OLED_SendCmd(0x8D); // 6. 电荷泵设置
    OLED_SendCmd(0x14); // 开启电荷泵
    OLED_SendCmd(0x20); // 7. 内存地址模式
    OLED_SendCmd(0x02); // 页地址模式 (Page Mode)
    OLED_SendCmd(0xA1); // 8. 列地址重映射 (A0->A1 左右翻转)
    OLED_SendCmd(0xC8); // 9. 行扫描方向翻转 (上下翻转)
    OLED_SendCmd(0xDA); // 10. COM 引脚配置
    OLED_SendCmd(0x12); // COM配置 (0x12 for 64行)
    OLED_SendCmd(0x81); // 11. 对比度设置
    OLED_SendCmd(0x7F); // 对比度值 (0x7F)
    OLED_SendCmd(0xD9); // 12. 预充电周期
    OLED_SendCmd(0xF1);
    OLED_SendCmd(0xDB);
    OLED_SendCmd(0x40);
    OLED_SendCmd(0xA4);
    OLED_SendCmd(0xA6);
    OLED_SendCmd(0xAF);
}