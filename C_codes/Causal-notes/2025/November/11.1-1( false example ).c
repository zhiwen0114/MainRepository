#include <stdio.h>
int swap(int a,int b){
    int t=a;
    a=b;
    b=t;
    return a,b;
}
int main(){
    int a=6,b=7;
    swap(a,b);
    printf("%d  %d",a,b);
    return 0;
}