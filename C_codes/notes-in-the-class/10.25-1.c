#include <stdio.h>
#include <stdlib.h>
int main()
{
    double sum=0;
    double number;
    int count=0;
    do{
        printf("please input your number: ");
        scanf("%lf",&number);
        if(number!=-1){
            count++;
            sum+=number;
            printf("\nThe average number is %.2f",sum*1.0/count);
            printf("\nNow the sum is: %.2f\n\n",sum);
            
        }
    }while (number!=-1);
return 0;
}