#include <stdio.h>
int main()
{
	int a,b=3,c=4,d;
	scanf("%d",&a);
	if (a>=1000)
	{
	 d=a+b+c;
    }
	else
	{
	 d=b+c;
	}
	printf("%d",d);
	return 0;
}
