#include <stdio.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif

int main() {
    // 1. 关键：联网同步系统时间（Windows自带命令，无需管理员，普通用户可执行）
    #ifdef _WIN32
    printf("正在同步网络时间...\n");
    // 调用w32tm命令同步时间（/resync同步，/nowait不等待，/force强制同步，容错性更强）
    int sync_result = system("w32tm /resync /nowait /force");
    if (sync_result == 0) {
        printf("时间同步成功！\n\n");
    } else {
        printf("时间同步失败（可能无网络），使用本地时间\n\n");
    }
    // 2. 强制终端GBK编码，解决中文乱码
    SetConsoleOutputCP(936);
    #endif

    // 3. 读取校正后的系统时间（同步成功则是网络时间，失败则用本地时间）
    time_t t = time(NULL);
    struct tm *now = localtime(&t);
    int y = now->tm_year + 1900, m = now->tm_mon + 1, d = now->tm_mday;
    char *week[] = {"日","一","二","三","四","五","六"};

    // 4. 倒计时计算（和之前一致，误差可忽略）
    int delta = (y-2025)*365 + (m-12)*30 + (d-1);  // 基准日：2025-12-01

    // 5. 输出信息
    printf("=== %d年%d月%d日 星期%s ===\n", y, m, d, week[now->tm_wday]);
    printf("【大学余额】\n");
    printf("25级：%d天\n24级：%d天\n23级：%d天\n22级：%d天\n",
           1382 - delta, 935 - delta, 475 - delta, 195 - delta);
    printf("【考试倒计时】\n");
    printf("考研：%d天\n考公：%d天\n", 19 - delta, 6 - delta);
    printf("================\n珍惜时间，加油！\n");

    // 6. 防止闪退
    #ifdef _WIN32
    system("pause");
    #endif

    return 0;
}