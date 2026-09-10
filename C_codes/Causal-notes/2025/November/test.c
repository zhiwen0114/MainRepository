#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
typedef int32_t i32;
typedef uint32_t u32;
int main(void)
{
    printf("我是杨智文");
    i32 a=0;
    u32 b;
    printf("%" PRId32 "\n",a);
    scanf("%" SCNu32,&b);
    printf("%" PRIu32 "\n",b);
    return 0;
}