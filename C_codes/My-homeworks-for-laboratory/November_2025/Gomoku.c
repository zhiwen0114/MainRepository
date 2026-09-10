#include "raylib.h"
#include "stdio.h"
#include "string.h"

#define ROWS 13  //13行13列
#define COLS 13
#define CELL_SIZE 60  //每个格子像素60
#define WIDTH (CELL_SIZE*COLS)   //长宽就是格子数*像素/格
#define HEIGHT (CELL_SIZE*ROWS)

#define OFFSET (CELL_SIZE/2)   //棋盘偏移量，让棋子落在线上

int board[ROWS+1][COLS+1]={0}; //棋盘数组，保存棋子状态，先都设为0
int currentplayer = 1 ;        //先设当前玩家为1
bool gameover =false;          //bool类型的gameover变量 判断游戏是否over


bool checkwin(int row,int col);  //检查函数

int main(void)
{
    InitWindow(WIDTH,HEIGHT,"Gomoku");  //初始化窗口
    SetTargetFPS(60);                   //设置60帧

    while(!WindowShouldClose())         //窗口循环，一次循环表示一帧
    {
        BeginDrawing();                 //开始绘制
        ClearBackground(RAYWHITE);      //清屏绘色
        DrawRectangleLines(OFFSET,OFFSET,(ROWS-1)*CELL_SIZE,(COLS-1)*CELL_SIZE,BROWN);  //画长方形边框
            for(int i=1;i<=11;i++){
                DrawLine(OFFSET,OFFSET+i*CELL_SIZE,WIDTH-OFFSET,OFFSET+i*CELL_SIZE,BROWN);
            }
            for(int j=1;j<=11;j++){
                DrawLine(OFFSET+j*CELL_SIZE,OFFSET,OFFSET+j*CELL_SIZE,WIDTH-OFFSET,BROWN);
            }  
            //画横线和竖线，不算边框应该画11次
        if (!gameover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)){  //读取鼠标
            int mouseX=GetMouseX();   //存储鼠标的XY坐标值
            int mouseY=GetMouseY();
            int col=mouseX/CELL_SIZE;  //这里的col和row是用于数组的下标，直接整数相除
            int row=mouseY/CELL_SIZE;  //整数相除可以取鼠标距离最近的那个格子
            //因为下棋的地方是格子的中间，却是线的交点。
            if(row>=0&&row<=ROWS&&col>=0&&col<=COLS&&board[row][col]==0) 
            {                         
                board[row][col] = currentplayer; //如果点在空格，就记这个格是currentplayer
                if(checkwin(row,col)) {          //每次落子都检查当前玩家是否胜利
                    gameover = true;
                } 
                currentplayer= (currentplayer==1)? 2 : 1; //没赢就换玩家了
            }
        } for(int i=0;i<ROWS;i++){  //这里是绘制棋子，为什么要用循环呢？因为：
                for(int j=0;j<COLS;j++){  //每一帧都要把当前所有有子的格子都画上
                    if(board[i][j]==1){   //所以遍历格子，只要=1或2都要画棋子
                        DrawCircle(OFFSET+j*CELL_SIZE,OFFSET+i*CELL_SIZE,CELL_SIZE/2-3,BLACK);
                    }
                    if(board[i][j]==2){
                        DrawCircle(OFFSET+j*CELL_SIZE,OFFSET+i*CELL_SIZE,CELL_SIZE/2-3,WHITE);
                        DrawCircleLines(OFFSET+j*CELL_SIZE,OFFSET+i*CELL_SIZE,CELL_SIZE/2-3,BLACK);
                    } //白棋采用内白外黑边的形式
                }
            }
        if(currentplayer==2) DrawText("It's time for white chess",0,0,28,BLACK);
        if(currentplayer==1) DrawText("It's time for black chess",0,0,28,BLACK);
        if(gameover == true&&currentplayer==1) DrawText("the winner is white",0,50,40,BLACK);
        if(gameover == true&&currentplayer==2) DrawText("the winner is black",0,50,40,BLACK);    
        EndDrawing();   //打印当前玩家和谁赢了
    }
    CloseWindow();
}


bool checkwin(int row,int col)
{       //先记count=1，然后遍历左右，有棋就+1，到5的话就返回true
    int count =1;
    int color = board[row][col];
    if(color == 0)  return false;
    for(int i=col+1;color==board[row][i] && i<COLS;i++) count++;
    for(int i=col-1;color==board[row][i] && i>=0;i--) count++;
    if(count>=5){ return true ; }
        //每次判断之前count要重置，这里是判断上下
    count =1;
    for(int i=row+1;color==board[i][col] && i<ROWS;i++) count++;
    for(int i=row-1;color==board[i][col] && i>=0   ;i--) count++ ;
    if(count>=5){ return true ; }
        //这是判断斜线
    count =1;
    for(int i=col+1,j=row+1;color==board[j][i] && i<COLS && j<ROWS;i++,j++) count++;
    for(int i=col-1,j=row-1;color==board[j][i] && i>=0 && j>=0;i--,j--) count++;
    if(count>=5){ return true ; }
    
    count =1;
    for(int i=col-1,j=row+1;color==board[j][i] && i>=0 && j<ROWS;i--,j++) count++;
    for(int i=col+1,j=row-1;color==board[j][i] && j>=0 && i<COLS;i++,j--) count++;
    if(count>=5){ return true ; }

    return false;  //都不满足就还是false
}