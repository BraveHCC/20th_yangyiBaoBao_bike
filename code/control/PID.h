#ifndef _CONTROLLER_H_
#define _CONTROLLER_H_


#include "zf_common_headfile.h"

struct pid_Loc_controler
{
    float KP;  // 比例系数
    float KI;  // 积分系数
    float KD;  // 微分系数
    float error;  // 偏差值
    float last_error;  // 上次偏差
    float integral_error; //积分偏差
    float integral_max;  //积分限幅
    char integer_full;  //积分使能标志位
    float max;   //输出限幅
    float output;//输出
};

struct pid_Inc_controler
{
    float KP;  // 比例系数
    float KI;  // 积分系数
    float KD;  // 微分系数
    float error;  // 偏差值
    float error1;  // 上次偏差
    float error2;  // 上上次偏差
    float max;   //输出限幅
    float output;//输出
};


extern int Dll_enable;
float PID_location(float setvalue, float actualvalue,struct pid_Loc_controler *PID);
float PID_increment(float setvalue, float actualvalue,struct pid_Inc_controler *PID);
float low_filter(float inData,float p);
void integral_clear(void);

#endif
