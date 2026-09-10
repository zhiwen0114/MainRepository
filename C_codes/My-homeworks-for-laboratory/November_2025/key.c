/*
在打包过程中，定义数组的时候还是费了一番劲改的，如果我想在后面从高到低遍历，
那么我的数组不能跟题目中完全一样，比如0001 0001对应数组的a[0][0],
但在图中其实是C（第四行第一列）。。。
*/
#include "stdio.h"
#include "stdint.h"
#define ROWS 4      //行
#define COLS 4      //列
struct KeyMap {        //定义一个结构，存储字符和行列信息
        char c;
        uint8_t cols;
        uint8_t rows;
    };
struct KeyMap keymap[]={
        {'1',0x01,0x01},{'2',0x02,0x01},{'3',0x04,0x01},{'4',0x08,0x01},
        {'5',0x01,0x02},{'6',0x02,0x02},{'7',0x04,0x02},{'8',0x08,0x02},
        {'9',0x01,0x04},{'0',0x02,0x04},{'A',0x04,0x04},{'B',0x08,0x04},
        {'C',0x01,0x08},{'D',0x02,0x08},{'E',0x04,0x08},{'F',0x08,0x08},
        {'\0',0x00,0x00}
    };
    //这里我用keymap数组来存储每个按键字符对应的行列数，因为要遍历，把最后一个多设一个'\0'
    //作为遍历的结束
        
void packing(uint8_t num,char a[ROWS][COLS]);  //打包函数声明
int analysis(char *keys);                      //解析函数声明

int main(void)
{
    char a[ROWS][COLS] = {  //定义二维数组为1-F字符
    {'C','9','5','1'},
    {'D','0','6','2'},
    {'E','A','7','3'},
    {'F','B','8','4'},    
    };
    int num=0;  
    printf("想输入数值请打1,想输入按键(字符)请打2 ");   //怎么直接判断输入的是字符串还是值？

    scanf("%d",&num);
    if(num==1){
        scanf("%x",&num);
        uint8_t num8=num & 0xFF;  //把十六进制num跟1111 1111按位与，只留下八位
        packing(num8,a);  //打包函数，a为数组首地址
        
    }
    if(num==2){
        char keys[1000];    //定义一个大数组来储存输入的字符串
        scanf("%s",keys);   //读取字符串
        int result = analysis(keys);  //result接收结果
        printf("0x%02X",result);      //用0x00形式输出
    }
    return 0;
}

//打包函数
void packing(uint8_t num,char a[ROWS][COLS]) 
{
    int b=0,c=0;
    for (int i=7;i>=4;i--){  //把i从7遍历到4，先对高四位进行检查
        b=(num>>i)&0x01;     //把八位num右移i位，一位一位检查是否为1
        if(b>0){             //如果为1就检查低四位
            for (int j=3;j>=0;j--){  //检查低四位
                c=(num>>j)&0x01;     //一步步检查是否为1
                if(c>0){     //如果为低四位也为1就可以打印当前字符了
                    printf("%c",a[i-4][j]); //打印字符
                }              
            }
        }
    }
}

//解析函数
//这个函数方案很多，求助好多ai，他们给了好多方案，蹲了好久才理出来简洁的思路
int analysis(char *keys)  
{
    uint8_t col_state = 0;  
    uint8_t row_state = 0;
    for(int i=0; keys[i]!='\0';i++ )  //遍历输入的keys数组的元素，也就是遍历每个按键
    {   
        for(int j=0; keymap[j].c !='\0'; j++){  //对每一个按键，一个个比对上面已有的表格，遍历到\0结束
            if(keymap[j].c == keys[i]){         //如果对上了，立即同步当前行列状态
                col_state  |= keymap[j].cols;  
                row_state  |= keymap[j].rows;
                break;                          //同步完了就跳出内循环遍历下一个字符
            }
        }
    }
    uint8_t result =(col_state<<4)|(row_state); 
    //col_state和row_state都是四位，把高四位往左移四位，再与第四位进行按位或，合成八位二进制数
    return  result;
}