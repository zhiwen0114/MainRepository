#include<stdio.h>
#include <stdint.h>
#include <inttypes.h>
#define Pi 3.1416
int main(void)
{
    double a,b,r,s;
    //判断用户想算椭圆还是圆
    int32_t num;
    printf("算圆输入1，算椭圆输入0\n");
    do
    {
        scanf("%"SCNd32"",&num);
        if(num==1){
            printf("请输入半径：\n");
            scanf("%lf",&r);
            s=r*r*Pi;
            printf("s = %lf\n",s);  //计算圆面积s=r*r*Pi
            break;
        }else if(num==0){
            printf("请输入长短轴半径（空格分开）：\n");
            scanf("%lf %lf",&a,&b);
            s=a*b*Pi;
            printf("s = %lf\n",s); //计算椭圆面积s=a*b*Pi
            break;
        }else printf("false! do it again\n");  //做出第三种情况，输错了可以重来
    }while(1);   //用do while循环，输入正确时第一轮就终止，输入不正确再输入一遍
    return 0;
}
/*
    
*/