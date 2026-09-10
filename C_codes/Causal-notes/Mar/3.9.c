#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>

int main()
{
int a=0; 

const int *b = &a;
int const *c = &a;
int * const d =&a;

switch (a){
    case 0 : printf(" ");
    break;
    default: printf("  ");
}


for(int i=0;i<=4;i++){
    if( i == 1){
        continue;
    }else if( i == 4){
        break;
    }
}

goto label;

printf("Don't goto");

label: 
printf("%d %p",a,&a);

return 0;

}