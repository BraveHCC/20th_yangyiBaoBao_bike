#ifndef _TURN_H
#define _TURN_H

#include "zf_common_headfile.h"

#define SERVO_MOTOR_L_MAX 1000// 定义主板上舵机活动范围 角度单车(760)越野(1750)
#define SERVO_MOTOR_R_MAX 600//1290~1800单车(640)越野(1350)
#define SERVO_MID_VALUE 760//舵机中值单车(710)越野(1550)
#define frequency_Dangle 8
#define frequency_Vangle 8

extern float Smooth_angle;
extern float Servo_angle;
extern float Turn_Gyaw;

void Servo_init(void);
void Servo_control(void);
void Dynamic_angle(void);
void Velocity_angle(void);
float Smooth_Angle_Control(float Angle_In,float Propor);

#endif
