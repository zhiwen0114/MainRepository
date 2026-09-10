#include <stdio.h>
int main()
{
	printf("请输入一个三位数：\n");
	int a;
	scanf("%d",&a);
	int b=a/100;
	int c=a%100/10;
	int d=a%100%10;
	int e=d*100+c*10+b;
	printf("逆序的三位数是：%d\n",e);
	system ("pause") ;
	return 0;
}
