#ifndef _LOWPASSFILTER_H
#define _LOWPASSFILTER_H

#include "zf_common_headfile.h"

// 定义低通滤波器结构体
typedef struct
{
    float Tf;           // 时间常量
    float Filter_Out;       // 上一个输出值
    float Filter_In;
    float Old_output;
} LowPassFilter;

extern LowPassFilter V_angle;
extern LowPassFilter X_V;
extern LowPassFilter Serve_Out;;
//extern LowPassFilter L_PHASEC;

float MY_LowPassFilter(LowPassFilter* filter, float x,float time_constant);

#endif
