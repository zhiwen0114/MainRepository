#include "raylib.h"
#include <math.h>

int main(void)
{
    
    const int screenWidth = 1600;
    const int screenHeight = 1000;
    InitWindow(screenWidth, screenHeight, "Birthday Cake for ");
    
    SetTargetFPS(60);
    float flameOffset = 0.0f;
    
    
    while (!WindowShouldClose())
    {
        flameOffset += 0.1f;
        
        BeginDrawing();
        
            ClearBackground(RAYWHITE);
            
            // 蛋糕托盘
            DrawRectangle(screenWidth/2 - 400, screenHeight/2 + 200, 800, 40, LIGHTGRAY);
            
            // 蛋糕底层
            DrawRectangleRounded((Rectangle){screenWidth/2 - 360, screenHeight/2 + 40, 720, 160}, 0.15f, 20, BROWN);
            // 蛋糕上层
            DrawRectangleRounded((Rectangle){screenWidth/2 - 320, screenHeight/2 - 60, 640, 100}, 0.15f, 20, BROWN);
            
            // 奶油装饰
            // 底层奶油边
            for (int i = 0; i < 36; i++)
            {
                DrawCircle(screenWidth/2 - 340 + i*20, screenHeight/2 + 40, 15, WHITE);
            }
            // 上层奶油边
            for (int i = 0; i < 32; i++)
            {
                DrawCircle(screenWidth/2 - 300 + i*20, screenHeight/2 - 60, 15, WHITE);
            }
            // 顶部奶油花
            DrawCircle(screenWidth/2, screenHeight/2 - 100, 50, PINK);
            DrawCircle(screenWidth/2, screenHeight/2 - 100, 35, BROWN);
            
            // 多根蜡烛
            int candlePositions[] = { -200, -100, 0, 100, 200 };
            for (int i = 0; i < 5; i++)
            {
                int x = screenWidth/2 + candlePositions[i];
                // 蜡烛主体
                DrawRectangle(x - 10, screenHeight/2 - 150, 20, 90, ORANGE);
                // 烛芯
                DrawRectangle(x - 3, screenHeight/2 - 150, 6, 8, DARKGRAY);
                
                // 动态火焰
                float height = 30 + sinf(flameOffset + i) * 8;
                DrawTriangle(
                    (Vector2){x, screenHeight/2 - 158},
                    (Vector2){x - 15 - cosf(flameOffset+i)*3, screenHeight/2 - 158 - height},
                    (Vector2){x + 15 + sinf(flameOffset+i)*3, screenHeight/2 - 158 - height},
                    YELLOW
                );
                DrawTriangle(
                    (Vector2){x, screenHeight/2 - 158},
                    (Vector2){x - 12 - cosf(flameOffset+i+1)*2, screenHeight/2 - 158 - height + 5},
                    (Vector2){x + 12 + sinf(flameOffset+i+1)*2, screenHeight/2 - 158 - height + 5},
                    ORANGE
                );
            }
            
            const char* mainText = "Happy Birthday!";
            const char* nameText = "";
            int mainTextWidth = MeasureText(mainText, 60);
            int nameTextWidth = MeasureText(nameText, 50);
            
            DrawText(mainText, screenWidth/2 - mainTextWidth/2, screenHeight/2 - 300, 60, DARKPURPLE);
            DrawText(nameText, screenWidth/2 - nameTextWidth/2, screenHeight/2 - 240, 50, PURPLE);
            
        EndDrawing();
    }
    
    CloseWindow();
    return 0;
}