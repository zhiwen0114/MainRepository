#include <stdio.h>
void minmax(int *min,int *max,int length,int a[])
{
    for(int i=0;i<length;i++)
    {
        if (*min >= a[i]){
            *min = a[i];
        }
        if(*max <= a[i]){
            *max = a[i];
        }
    }
}
int main(void)
{
    int min,max,length,a[]={1,2,3,4,6,8,9,23,45,67};
    length=sizeof(a)/sizeof(a[0]);
    min =a[0];
    max =a[0];
    minmax(&min,&max,length,a);
    printf("%d,%d",min,max);
    return 0;
}