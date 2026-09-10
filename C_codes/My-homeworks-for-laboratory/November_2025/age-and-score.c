#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
typedef uint16_t student_id_t;
int main(void)
{
    printf("please input your age and score:\n");
    printf("用空格分隔\n");
    student_id_t a,b;
    scanf("%" SCNu16 "%" SCNu16,&a,&b); //用宏读取16位无符号整形
    printf("十进制年龄：%-3"PRIu16"\t" "%#-3"PRIx16 "\n",a,a);
    printf("十进制成绩：%-3"PRIu16"\t" "%#-3"PRIx16 "\n",b,b);
    printf("6""7");//测试
    
    return 0;
}  
    //个人理解：宏"取代"了%后面的d x u等符号的作用，码字时码 "% "PRIu16" ",a;   XXX
    //就是把符号替换成"宏"   XXX
    //理解有误⬆
    //宏应该直接跟在"％-03"后面，PRI和SCN一样
    //敲错了编辑器会帮改正，也能运行，其实是错的
    //一个printf可以输出多个"" 