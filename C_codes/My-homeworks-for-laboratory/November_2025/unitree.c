#include "stdio.h"   
#include "stdint.h"  //固定位数整形
#include "inttypes.h"//宏
#include "string.h"  //strlen 计算数组长度不算 '\0'  
#include "stdlib.h"  //strtoull 把字符串转换为整数
#include "ctype.h"   //isxdigit 检验字符是否为16进制数中的字符
#define Pi 3.14159   //Pi
int main(void)
{
    
    char a[100]={0};  //先初始化一个够大的数组
    scanf("%s",a);    //读入
    if(strlen(a)!=32) {  
        printf("ERROR\n"); 
        return 0;
        }                          //检查是否32位字符串
    else {                         //再检查是否有无效字符
        for(int i=0;i<32;i++){
            if(!isxdigit(a[i])){   //isxdigit可以检查是否为16进制字符
                printf(" %d ,ERROR\n",i+1);
                return 0;
            }
        }
    }
    char b[17];
    memcpy(b,a,16*sizeof(b[0]));  //第四题的memcpy，把32位分成两个16位
    b[16]='\0';                   //然后把16个元素复制给高低16位
    char c[17];                   
    memcpy(c,a+16,16*sizeof(b[0]));
    c[16]='\0';
    uint64_t high16 = strtoull(b,NULL,16); //这个函数是把字符串转换为整数，支持2－32进制，在stdlib.h
    uint64_t low16 = strtoull(c,NULL,16);
    uint16_t CRC16 =  (high16>>48) & 0xFFFF; //这里我是从高到低分离，其实不如从低到高分离直观
    uint16_t FORCE =  (high16>>35) & 0xFFF;  
    uint8_t MERROR =  (high16>>32) & 0x07 ;
    uint16_t TEMP  =  (high16>>24) & 0xFF ;
    uint32_t ANGLEfbk = ( ((high16 & 0xFFFFFF)<<8) | ( (low16>>56)&0xFF ) );  
    double ANGLE = ANGLEfbk*2*Pi/32768;
    uint16_t Wfbk  =  (low16>>40)  & 0xFFFF; double W=Wfbk*2*Pi/256;
    int16_t  Tfbk  =  (low16>>24)  & 0xFFFF; double T=Tfbk/256.0; 
    uint8_t STATUS =  (low16>>20)  & 0x07;   //注意！虽然T是double，但是右侧如果是两个整数除法，结果仍然会错
    uint8_t ID     =  (low16>>16)  & 0x0F;   //注意！虽然T是double，但是右侧如果是两个整数除法，结果仍然会错
    uint16_t HEAD1 =  (low16>>8)   & 0xFF;   //注意！虽然T是double，但是右侧如果是两个整数除法，结果仍然会错
    uint16_t HEAD2 =  (low16)      & 0xFF;   //可是被它害不浅 。。。
      
    printf("HEAD:%#" PRIX16"%"PRIX16  "\n",HEAD1,HEAD2);  //题目要求要两个分开输出
    printf("ID:%"    PRId8   "\n", ID );
    printf("STATUS:%"PRIx8   "\n",STATUS);
    printf("T:%lf\n",T);   
    printf("W:%lf\n",W);
    printf("ANGLE:%lf\n",ANGLE);
    printf("TEMP:%"  PRId16   "\n",TEMP);
    printf("MERROR:%"PRIx8   "\n",MERROR);
    printf("FORCE:%" PRId16  "\n",FORCE);
    printf("CRC16:%#" PRIX16   "\n",CRC16);
return 0;
}

/*
小端发送的意思是把每个数串从右往左排（不是每个数从右往左排）
也就是每个有意义的数串，按二进制从左往右排
*/
/*
分离数据时，我是从高到低分离，其实不如从低到高分离直观
是因为刚开始我以为是大端，后来改成小端，在原基础上缝缝改改
后来发现，因为中间涉及到一个跨高低位的数，从高往低数反而还符合逻辑了
算了，都能想清楚，没关系。
这次新学了ctype的isxdigit  stdlib的strtoull 很好用
*/