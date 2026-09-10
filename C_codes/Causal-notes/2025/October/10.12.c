#include <stdio.h>
int main()
{
	printf("À×´ï²âËÙÎª£º");
	double velocity=0;
	scanf("%lf",&velocity);
	if (velocity>60.0) 
	{
		printf("speed: %.2f - speeding\n",velocity);
	}
	else
	{
		printf("speed: %.2f - OK\n",velocity);
	}
	system ("pause");
	return 0;
}
