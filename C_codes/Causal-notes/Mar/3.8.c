#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>

    /*
    int a=0;
    struct ac {
        int a;
        char c;
        char b;
    }ac1;
    
    struct ab {
        char a1;
        int aa;
        char bb;
    } ab1;
    __attribute__((packed)); //no align

    union abc {
        int a;
        char b;
    }abc1;
    abc1.a=0x1234;
    //printf("%x,%x",abc1.a,abc1.b);
    struct package {
        unsigned char id;
        union abcd {
            unsigned char payload[24];
            struct ac ac2;
            struct ab ab2;
        };
    };
    void send_package ( void *data,int len){
        struct package *p = (struct package *)data;

        uart_sent(p->id);
        for(int i=0;i<=23;i++){
            uart_sent(payload[i]);
        }
    }.  
    
    */

    
    //回调函数+函数指针练习
    typedef int (*op_callback)(int,int);
    //定义一个函数指针，它指向的函数，接受两个int，返回一个int

    //写相加和相减函数
    int add(int a,int b) {return a+b;}
    int sub(int a,int b) {return a-b;}

    //定义一个calc函数，需要接受两个int变量，和一个函数指针变量
    int calc(int a,int b,op_callback callback){
        return callback(a,b);
    }
    int main() {
    int a=2,b=3;

    printf("%d\n",calc(a,b,add) );
    printf("%d\n",calc(a,b,sub) );
    
    return 0;
}