#ifndef _PID_H_
#define _PID_H_


#include "zf_common_headfile.h"



extern struct pid_Loc_controler PID_Y_InnerLoop;
extern struct pid_Loc_controler PID_Y_OutLoop;
extern struct pid_Loc_controler PID_Y_SpeedLoop;
extern struct pid_Loc_controler PID_Z_Servoloop;
extern struct pid_Loc_controler dynamic_angle;
extern struct pid_Loc_controler velocity_angle;


#endif
