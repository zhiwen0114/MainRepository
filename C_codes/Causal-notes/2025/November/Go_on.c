#include "stdio.h"
#include "time.h"

#ifdef _WIN32   //强制转换成gbk编码输出exe文件
#include "windows.h"
#endif  
int main(void)
{
#ifdef _WIN32
SetConsoleOutputCP(936);
#endif

time_t t = time(NULL);
struct tm *now = localtime(&t); //"time.h"库里的函数

int y=now->tm_year+1900, m=now->tm_mon+1, d=now->tm_mday;
char* week[]={"日","一","二","三","四","五","六"};
char* w=week[now->tm_wday];  

printf("现在是%d年%d月%d日,星期%s\n",y,m,d,w);

int delta=(y-2025)*360+(m-12)*30+(d-1);

printf("25级大学余额:%d\n",1382-delta);
printf("24级大学余额:%d\n",925-delta);
printf("23级大学余额:%d\n",475-delta);
printf("22级大学余额:%d\n",195-delta);
printf("距离25考研:%d\n",19-delta);
printf("距离26考研:%d\n",19-delta+365);
printf("距离27考研:%d\n",19-delta+365*2);
printf("距离28考研:%d\n",19-delta+365*3);
printf("时光如梭,岁月如歌。\n珍惜时间,知难而进！\n让每天都过得有意义");
getchar();
return 0;
}