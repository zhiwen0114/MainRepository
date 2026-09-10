//
// Created by YZW on 2026/5/23.
//
#include "MPU6050.h"
#include "Filter.h"


/*
 *一阶低通滤波更新函数
 */
void filter_1(MPU6050_t *DataStruct) {
    //一阶低通滤波
    static int isFirstRun = 1;
    static double lastWrote = 0.0;
    float alpha = 0.15;
    if (isFirstRun) {
        isFirstRun = 0;
        lastWrote = DataStruct->Accel_Y_RAW;
        DataStruct->Ay_f1 = lastWrote;
    }
    else {
        DataStruct->Ay_f1=  DataStruct->Accel_Y_RAW*alpha+(1-alpha)*lastWrote;
        lastWrote = DataStruct->Ay_f1;
    }
}

/*
 *巴特沃斯二阶低通系数计算函数
 */
void Butter2LP_Calc(Butter2LP *filt,float fs,float fc) {  // fs采样频率 fc截止频率
    const float Q = 0.70710678f;
    float w0 = 2.0f * 3.14159265f * fc / fs;  // ω
    float sin_w0 = sinf(w0);
    float cos_w0 = cosf(w0);
    float alpha = sin_w0 / (2.0f * Q);  // α

    // 未归一化系数
    float b0 = (1.0f - cos_w0) / 2.0f;
    float b1 = 1.0f - cos_w0;
    float b2 = b0;
    float a0 = 1.0f + alpha;
    float a1 = -2.0f * cos_w0;
    float a2 = 1.0f - alpha;

    // 归一化
    filt->b0 = b0 / a0;
    filt->b1 = b1 / a0;
    filt->b2 = b2 / a0;
    filt->a1 = a1 / a0;
    filt->a2 = a2 / a0;

    // 历史值清零（冷启动）
    filt->x1 = 0.0f;
    filt->x2 = 0.0f;
    filt->y1 = 0.0f;
    filt->y2 = 0.0f;
}

/*
 *巴特沃斯二阶低通更新函数
 */
void Butter2LP_Update(MPU6050_t *DataStruct,Butter2LP *filt) {
    DataStruct->Gy_f2 = filt->b0 * DataStruct->Gyro_Y_RAW
                        + filt->b1 * filt->x1
                        + filt->b2 * filt->x2
                        - filt->a1 * filt->y1
                        - filt->a2 * filt->y2;
    // 更新历史值
    filt->x2 = filt->x1;
    filt->x1 = DataStruct->Gyro_Y_RAW;
    filt->y2 = filt->y1;
    filt->y1 = DataStruct->Gy_f2;

}