#include <stdio.h>
#include <stdlib.h>
int main()
{
	printf("输入您的身高（米）\n");
    
    double height_m=0;
    
	scanf("%lf",&height_m);
    
    int foot=height_m/0.3048;
    double inch=(height_m/0.3048-foot)*12;
    
	printf("您高%d英尺%.2f英寸\n",foot,inch);	
	getchar();
	return 0;
}
