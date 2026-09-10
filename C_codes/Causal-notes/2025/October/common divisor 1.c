#include <stdio.h>
#include <stdlib.h>
int main()
{
    int a,b,c=1,e =0;
    scanf("%d %d",&a,&b);
    for (;  ;c++){

        if(a%c==0 && b%c==0) { 
            e=c;
        }
        if(c>=a||c>=b)break;    
    }
    
    printf(" the greatest common divisor is %d",e);
}