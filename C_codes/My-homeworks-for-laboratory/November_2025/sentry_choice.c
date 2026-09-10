#include "stdio.h"
#include "stdint.h"
#include "inttypes.h"

int convert(int32_t yaw_angle);  
//定义一个角度转换函数，用来转换不在[-180,180]的角度

int main(void)
{
    int32_t yaw_angle =0; 
    int32_t ya=yaw_angle;       //yaw_angle变成ya
    int32_t b1=-135, b2=-45, b3=45, b4=135;  //board1234,赋角度
    printf("input yaw_angle:\t"); 
    scanf("%"SCNd32,&ya);    //确保输入后一定是d32  
    ya = convert(ya);   //转换成正确的yaw_angle
    if(ya > 0){                         //这里先把区间拆分为正角度或负角度
        if(ya<90){                     
            printf("3\n");                // （0,90）
        }else if(ya>90 && ya!=180){     
            printf("4\n");                // （90,180）
        }else if(ya == 90){             
            printf("3\n");                //  =90
        }else {printf("1\n");}            // =180

    }else if(ya<0){
        if(ya>-90){                     
            printf("2\n");                // （-90,0）
        }else if(ya<-90 && ya!=-180){
            printf("1\n");                // （-180，-90）
        }else if(ya == -90){
            printf("1\n");                //  =-90
        }else {printf("1\n");}
    }else {printf("2\n");}                // =-180
    getchar();
    return 0;
}

int convert(int32_t yaw_angle){
    yaw_angle%=360;  //把大于360角度的值先转换成小于360的
    if(yaw_angle >180){
        yaw_angle -= 360; //比如把200度转换成-160度
    }else if(yaw_angle <-180){
        yaw_angle +=360; //比如把-200度转换成160度
    }
    return yaw_angle;
}
/*
这里先把区间拆分为正角度或负角度，我的方案是直接比对angle所在的区间。
或者也可以在if的条件判断里分成四个区间，这样就是四个区间对应四个甲板数字
但是这样的话（）中的条件也很复杂，感觉两种写法复杂度差不多。思路一样的
第二种写法是这样的
if (yaw_angle >= -90 && yaw_angle <= 0)
         printf("2\n");
     else if (yaw_angle > 0 && yaw_angle <= 90)
         printf("3\n");
     else if (以此类推)
*/

