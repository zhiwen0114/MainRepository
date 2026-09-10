#include<stdio.h>
#include<stdlib.h>
void mm(int *min,int *max,int a[],int length) ;
int main(void)
{
    int a[]={1,2,3,34,45,76,67,89,54};
    int min,max;
    int length= sizeof(a)/sizeof(a[0]);
    mm(&min,&max,a,length);
    printf("%d,%d",min,max);
    system("pause");
    return 0;
}
void mm(int *min,int *max,int a[],int length)
{
     *min = a[0];
     *max = a[0];
    for(int i=0;i<length;i++){
        if(*max<=a[i]){
            *max = a[i];
        }
        if(*min>=a[i]){
            *min = a[i];
        }
    }
}