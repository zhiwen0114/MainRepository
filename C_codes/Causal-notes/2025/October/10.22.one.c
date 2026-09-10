#include <stdio.h>
#include <stdlib.h>
int main()
{
    int a;
    printf("Enter a:");
    scanf("%d",&a);
    int b=a<0;
    switch(b) {
        case 1: printf("y=-1"); break;
        case 0: printf("y= %d",2*a);break;
    }
    return 0;
}