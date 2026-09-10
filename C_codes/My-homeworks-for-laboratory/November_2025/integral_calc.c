#include "stdio.h"
#include "stdint.h"
#include "inttypes.h"      
int main(void)
{

    uint32_t n=10000000;
    double T=0;
    double   x;
    printf("请输入x:\n");
    scanf("%lf",&x);
    double t=x/n; //把x分成n段
    double y=t;  
    for (int32_t i=0; i<n-1 ;i++)  //这里算了n-1次
    {
        T+=(1.0/ (t*t*t*t*t+1) )*y;   //f(ki)*小区间长度y
        t+=y;                // ki = k(i-1) + 区间长度t
    }
    T+=(1/ (x*x*x*x*x+1) )*y;     //T表示最终结果
    printf("%lf",T);
    return 0;
}

/*
这里学长给我们的算法是右矩形法，相对于梯形法更好实现
结果好像没那么精准，这个程序5.999999的结果是1.028766
*/