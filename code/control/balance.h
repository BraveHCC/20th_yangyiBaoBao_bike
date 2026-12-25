#ifndef _BALANCE_H_
#define _BALANCE_H_


#include "zf_common_headfile.h"

extern uint8 count_Y_inner;
extern uint8 count_Y_out;
extern uint8 count_Y_speed;

#define frequency_Y_inner  2
#define frequency_Y_out    4//6//3
#define frequency_Y_speed  8//3//6

extern float Balance_roll;
extern float PID_roll;
extern float PID_Gyro_roll;
extern float PID_Speed;
extern float Dead_Torque;

void balance_control(void);
void turn_control(void);
void protect(void);

#endif
