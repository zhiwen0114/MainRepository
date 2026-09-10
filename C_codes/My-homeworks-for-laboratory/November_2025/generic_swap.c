#include"stdio.h"
#include"string.h"  //memcpy
#include "stdlib.h" //malloc free

void swap(void*a,void*b,size_t size)    //泛型交换
{                                    //用void*接收任何类型的变量，还得接受一个内存一样的szie
    void *temp =malloc(size);        //我需要用一个同样是任何类型都能储存的变量，而且内存大小要与输入的相等
    memcpy(temp,a,size);             //用malloc动态分配内存，用size_t类型的size存储
    memcpy(a,b,size);         
    memcpy(b,temp,size);
    free(temp);                      //每次函数运行完都释放内存
}
                 //检验环节
int main(void)
{
    int d1=9,d2=10;
    char c1='A',c2='B';
    int* p1= &d1 , *p2=&d2;
    int x1[]={1,2,3,4,5} , x2[]={6,7,8,9,10};
    struct state {int x,y;}s1,s2;
    s1.x=1, s1.y=2;  
    s2.x=3, s2.y=4;
            // 调用swap交换不同类型数据
    swap(&d1, &d2, sizeof(int));          
    swap(&c1, &c2, sizeof(char));        
    swap(x1, x2, sizeof(int)*5);        
    swap(&s1, &s2, sizeof(struct state));
    

    printf("%d,%d\n",d1,d2);
    
    printf("%c,%c\n",c1,c2);
    
    for(int i=0;i<5;i++) { printf("%d\t",x1[i]); }   printf("\n");
    
    printf("%d\n",s1.x);
    
    printf("%#04x\t",*p1);
    swap(&p1,&p2,sizeof(int*));
    printf("%#04x\n",*p1);

    return 0;
}