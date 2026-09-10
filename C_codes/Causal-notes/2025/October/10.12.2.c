#include <stdio.h>
int main()
{
	int a=0;
	printf("这是他三天打鱼两天晒网的第：\n"); 
	scanf("%d",&a);
	printf("那么今天他在");
	int b=a%5;
	if (b>=1&&b<=3)
	{
		printf("打鱼"); 
	}
	else
	{
		printf("晒网\n"); 
	}
	system("pause") ;
	return 0;
	 
}
