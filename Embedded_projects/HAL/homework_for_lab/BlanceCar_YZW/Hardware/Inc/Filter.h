//
// Created by YZW on 2026/5/23.
//

#ifndef YZW_FILTER_H
#define YZW_FILTER_H

#include "MPU6050.h"
#include <math.h>

typedef struct {
    float b0,b1,b2,a1,a2;
    float x1,x2,y1,y2;
}Butter2LP;

void filter_1(MPU6050_t *DataStruct);
void Butter2LP_Calc(Butter2LP *filt,float fs,float fc);
void Butter2LP_Update(MPU6050_t *DataStruct,Butter2LP *filt);
#endif //YZW_FILTER_H