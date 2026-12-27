#include"parameter.h"

//角速度内环
struct pid_Loc_controler PID_Y_InnerLoop = {
        .KP = 0,//4.2,//
        .KI = 0,
        .KD = 0,//
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 20,
        .integer_full = 0,
        .max = 10,
        .output = 0
};

//角度中环  平衡
struct pid_Loc_controler PID_Y_OutLoop = {
        .KP = 2.7500,//8.80,//1.0,//
        .KI = 0,
        .KD = 1.150,//6.250,//0.5,////-1.8
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 0,
        .integer_full = 0,
        .max = 10,
        .output = 0
};

//速度外环  动量轮
struct pid_Loc_controler PID_Y_SpeedLoop = {
        .KP = 0.039250,//0.00500,//0.01150,//,//0.0325  0.032
        .KI = 0.000150,//0.000050,//-0.000085,//-0.0001
        .KD = 0,
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 5000,
        .integer_full = 0,
        .max = 10,
        .output = 0
};

//舵机转向环
struct pid_Loc_controler PID_Z_Servoloop = {
        .KP = 12,//
        .KI = 0,
        .KD = 2,
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 10000,
        .integer_full = 0,
        .max = 300,
        .output = 0
};

//压弯
struct pid_Loc_controler dynamic_angle = {
        .KP = 0.058,//
        .KI = 0,
        .KD = 0.0054,
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 10000,
        .integer_full = 0,
        .max = 5,
        .output = 0
};

struct pid_Loc_controler velocity_angle = {
        .KP = 0,//
        .KI = 0,
        .KD = 0,
        .error = 0,
        .last_error = 0,
        .integral_error = 0,
        .integral_max = 10000,
        .integer_full = 0,
        .max = 5,
        .output = 0
};
