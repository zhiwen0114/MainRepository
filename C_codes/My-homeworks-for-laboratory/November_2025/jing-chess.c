/*
—————————————
|   |   |   |
—————————————
|   |   |   |
—————————————
|   |   |   |
—————————————
*/

#include <stdio.h>
#include <stdlib.h>
#define num 3

void chess(char mm[num][num]);

int main(void)
{
    printf("玩家是O和X 第一个走的是O\n");
    printf("敲键盘的时候敲（数字）（空格）（数字）\n");
    printf("例如:2 3表示第二行第三列\n");
    printf("打重了或者数字不在1~3的会让你重打\n");
    char mm[num][num] ={
        {' ', ' ', ' '},
        {' ', ' ', ' '},
        {' ', ' ', ' '},
    };
    chess(mm);
    int i, j = 1;
    int game = 1;
    char gamer;
    for (i = 0; i < 9; i++)
    {
        j *= -1;
        int b, c;
        scanf("%d %d", &b, &c);
        if (b < 1 || b > num || c < 1 || c > num)
        {
            printf("please input again\n");  //判断判断是不是下出格了
            i--;
            j *= -1;
        }
        else if (mm[b - 1][c - 1] != ' ')
        {
            printf("please input again\n");  //判断是不是要下已经下了的地方
            i--;
            j *= -1;
        }
        else
        {
            if (j > 0)
            {
                mm[b - 1][c - 1] = 'X';   //j初始值为-1（已经*=-1），如果此时大于零则为X
                gamer = 'X';
            }
            else
            {
                mm[b - 1][c - 1] = 'O';  //那么第一个走的就是O了
                gamer = 'O';
            }
            chess(mm);

            int w;
            for (w = 0; w < num; w++)
            {
                if (mm[0][w] == mm[1][w] && mm[1][w] == mm[2][w] && (mm[0][w] == 'X' || mm[0][w] == 'O'))
                {
                    printf("game over!the winner is %c\n", gamer);
                    game = 0;
                    break;
                }
                if (mm[w][0] == mm[w][1] && mm[w][1] == mm[w][2] && (mm[w][0] == 'X' || mm[w][0] == 'O'))
                {
                    printf("game over!the winner is %c\n", gamer);
                    game = 0;
                    break;
                }
            }
            if (mm[0][0] == mm[1][1] && mm[1][1] == mm[2][2] && (mm[0][0] == 'X' || mm[0][0] == 'O'))
            {
                printf("game over!the winner is %c\n", gamer);
                game = 0;
            }
            if (mm[2][0] == mm[1][1] && mm[1][1] == mm[0][2] && (mm[2][0] == 'X' || mm[2][0] == 'O'))
            {
                printf("game over!the winner is %c\n", gamer);
                game = 0;
            }
        }
        if (game == 0)
        {
            break;
        }
    }if (game == 1){
        printf("你们平了\n");
    }
    system("pause");
    return 0;
}

void chess(char mm[num][num])
{
    printf("—————————————\n");      //这里函数是要打印井字棋格子，
    printf("|");                    //现在那九个格子都是空的（空字符）
    printf(" %c ", mm[0][0]);       //把他们设成mm[][]
    printf("|");                    //这样等我们给数组赋字符的时候
    printf(" %c ", mm[0][1]);       //就能把XO当作字符填进去了
    printf("|");
    printf(" %c ", mm[0][2]);
    printf("|\n");
    printf("—————————————\n");
    printf("|");
    printf(" %c ", mm[1][0]);
    printf("|");
    printf(" %c ", mm[1][1]);
    printf("|");
    printf(" %c ", mm[1][2]);
    printf("|\n");
    printf("—————————————\n");
    printf("|");
    printf(" %c ", mm[2][0]);
    printf("|");
    printf(" %c ", mm[2][1]);
    printf("|");
    printf(" %c ", mm[2][2]);
    printf("|\n");
    printf("—————————————\n");
}