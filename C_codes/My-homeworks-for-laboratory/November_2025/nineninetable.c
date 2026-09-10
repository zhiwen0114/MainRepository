#include <stdio.h>
#include <stdlib.h>
int main(void)
{   
    int c;
    for(int a=1;a<=9;a++ ){
        for(int b=1;b<=9;b++){
            c=a*b;
            if (a<=b){
                printf("%2d*%2d=%2d\t",a,b,c);  
            }
        }
        printf("\n"); 
    }
    system("pause");
    return 0;
}