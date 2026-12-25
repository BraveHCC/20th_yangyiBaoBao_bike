#include "LowPassFilter.h"

LowPassFilter V_angle;
LowPassFilter X_V;
LowPassFilter Serve_Out;
//LowPassFilter L_PHASEC;

// 低通滤波器操作
float MY_LowPassFilter(LowPassFilter* filter, float x,float time_constant)
{

    filter->Tf = time_constant;
    float alpha = filter->Tf;
    filter->Filter_In = x;
    filter->Filter_Out = alpha * filter->Filter_In + (1.0f - alpha) * filter->Old_output; // 计算滤波输出
    filter->Old_output = filter->Filter_Out; // 更新上一个输出值

    return filter->Filter_Out; // 返回滤波后的值
}
