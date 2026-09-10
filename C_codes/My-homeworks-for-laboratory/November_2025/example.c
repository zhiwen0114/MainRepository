#include "raylib.h"

// 五子棋核心参数
#define ROWS 15
#define COLS 15
#define CELL_SIZE 40
#define WINDOW_WIDTH (CELL_SIZE * (COLS + 1))
#define WINDOW_HEIGHT (CELL_SIZE * (ROWS + 1))
#define OFFSET (CELL_SIZE / 2)

int board[ROWS][COLS] = {0};
int currentPlayer = 1;
bool gameOver = false;

// 胜负判断函数
bool CheckWin(int row, int col) {
    int color = board[row][col];
    if (color == 0) return false;

    // 横向
    int count = 1;
    for (int j = col+1; j < COLS && board[row][j] == color; j++) count++;
    for (int j = col-1; j >=0 && board[row][j] == color; j--) count++;
    if (count >=5) return true;

    // 纵向
    count = 1;
    for (int i = row+1; i < ROWS && board[i][col] == color; i++) count++;
    for (int i = row-1; i >=0 && board[i][col] == color; i--) count++;
    if (count >=5) return true;

    // 右斜
    count = 1;
    for (int i=row+1, j=col+1; i<ROWS && j<COLS && board[i][j]==color; i++,j++) count++;
    for (int i=row-1, j=col-1; i>=0 && j>=0 && board[i][j]==color; i--,j--) count++;
    if (count >=5) return true;

    // 左斜
    count = 1;
    for (int i=row+1, j=col-1; i<ROWS && j>=0 && board[i][j]==color; i++,j--) count++;
    for (int i=row-1, j=col+1; i>=0 && j<COLS && board[i][j]==color; i--,j++) count++;
    if (count >=5) return true;

    return false;
}


int main() {
    InitWindow(WINDOW_WIDTH, WINDOW_HEIGHT, "五子棋 - Raylib版");
    SetTargetFPS(60);

    while (!WindowShouldClose()) {
        BeginDrawing();
        ClearBackground(RAYWHITE);

        // 绘制棋盘
        DrawRectangleLines(OFFSET, OFFSET, CELL_SIZE*COLS, CELL_SIZE*ROWS, BROWN);
        for (int i = 0; i < ROWS; i++) {
            DrawLine(OFFSET, OFFSET + i*CELL_SIZE, OFFSET + (COLS-1)*CELL_SIZE, OFFSET + i*CELL_SIZE, BROWN);
        }
        for (int j = 0; j < COLS; j++) {
            DrawLine(OFFSET + j*CELL_SIZE, OFFSET, OFFSET + j*CELL_SIZE, OFFSET + (ROWS-1)*CELL_SIZE, BROWN);
        }

        // 鼠标落子
        if (!gameOver && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            int mouseX = GetMouseX();
            int mouseY = GetMouseY();
            int col = (mouseX - OFFSET + CELL_SIZE/2) / CELL_SIZE;
            int row = (mouseY - OFFSET + CELL_SIZE/2) / CELL_SIZE;

            if (row >= 0 && row < ROWS && col >=0 && col < COLS && board[row][col] == 0) {
                board[row][col] = currentPlayer;
                if (CheckWin(row, col)) {
                    gameOver = true;
                } else {
                    currentPlayer = (currentPlayer == 1) ? 2 : 1;
                }
            }
        }

        // 绘制棋子
        for (int i = 0; i < ROWS; i++) {
            for (int j = 0; j < COLS; j++) {
                if (board[i][j] == 1) {
                    DrawCircle(OFFSET + j*CELL_SIZE, OFFSET + i*CELL_SIZE, CELL_SIZE/2 - 2, BLACK);
                } else if (board[i][j] == 2) {
                    DrawCircle(OFFSET + j*CELL_SIZE, OFFSET + i*CELL_SIZE, CELL_SIZE/2 - 2, WHITE);
                    DrawCircleLines(OFFSET + j*CELL_SIZE, OFFSET + i*CELL_SIZE, CELL_SIZE/2 - 2, LIGHTGRAY);
                }
            }
        }

        // 文字提示
        if (!gameOver) {
            const char* playerText = (currentPlayer == 1) ? "当前玩家：黑棋" : "当前玩家：白棋";
            DrawText(playerText, 20, 20, 20, GRAY);
        } else {
            const char* winText = (currentPlayer == 1) ? "黑棋获胜！" : "白棋获胜！";
            DrawText(winText, WINDOW_WIDTH/2 - MeasureText(winText, 30)/2, WINDOW_HEIGHT - 50, 30, RED);
            DrawText("按R键重新开始", WINDOW_WIDTH/2 - MeasureText("按R键重新开始", 20)/2, WINDOW_HEIGHT - 20, 20, GRAY);
        }

        // 重新开始
        if (gameOver && IsKeyPressed(KEY_R)) {
            for (int i=0; i<ROWS; i++) {
                for (int j=0; j<COLS; j++) {
                    board[i][j] = 0;
                }
            }
            gameOver = false;
            currentPlayer = 1;
        }

        EndDrawing();
    }

    CloseWindow();
    return 0;
}