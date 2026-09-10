/*
这次程序用raylib图形库，采用静态链接，vscode的编译器用了railib包里内置的gcc
*/
#include "raylib.h" 

#define ROW 13  //13行
#define COLUMN 13   //13列
#define CELL_SIZE 80    
#define WINDOW_WIDTH (CELL_SIZE*(COLUMN+1))  //窗口长宽是行列数加1乘每格像素
#define WINDOW_HEIGHT (CELL_SIZE*(ROW+1))    //加1是14格，中间有13条线，在线上下棋

int main(void) {
    InitWindow(WINDOW_HEIGHT,WINDOW_WIDTH,"666");
    SetTargetFPS(60);
    while (!WindowShouldClose())
    {
        BeginDrawing();
        ClearBackground(BEIGE);
        // DrawText("Hello raylib 666",700,200,40,RED);
        // DrawCircle(700,200,40,Fade(GREEN,0.5f));
        // DrawLine(700,200,1120,1120,VIOLET);
        // DrawLine(700,200,0,0,VIOLET);
        // DrawLine(0,0,1120,1120,VIOLET);
        // DrawRectangle(700,200,400,400,Fade(VIOLET,0.4f));
        // DrawTriangle((Vector2){700,200},(Vector2){0,0},(Vector2){1119,1119},Fade(PURPLE,0.2f));
        // EndDrawing();

        



    }
    CloseWindow();
    return 0;
}
