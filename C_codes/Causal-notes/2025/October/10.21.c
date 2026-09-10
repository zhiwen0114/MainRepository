#include <stdio.h>
#include <stdlib.h>
int main ()
{
    int a;
    scanf("%d",&a);
    if( a>10){
    printf("666\n");
    }else if (a==10){
        printf("更牛逼\n");
    }else if (a<5){
        printf(" you do a tedious job!\n");
    }else {
     printf("You are right");
    }
    system ("pause");
    return 0 ;
}