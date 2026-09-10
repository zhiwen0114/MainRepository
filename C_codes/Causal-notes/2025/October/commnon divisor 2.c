#include <stdio.h>
#include <stdlib.h>
int gcd(int a,int b){
        for (int t=0;b!=0;){
            t=b;
            b=a%b;
            a=t;
        }
}

int main (){
    int num1,num2,result;
    printf("please input two numbers:\n");
    scanf ("%d %d",&num1,&num2);
    result = gcd(num1,num2);
    printf ("your result: %d\n",result);
    system("pause");
    return 0;
}