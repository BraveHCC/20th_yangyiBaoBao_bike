#include"balance.h"

float Dead_Torque = 0;
float Balance_roll = 0.40;
float PID_roll;
float PID_Gyro_roll;
float PID_Speed;

uint8 count_Y_inner = 0;
uint8 count_Y_out = 0;
uint8 count_Y_speed = 0;

void balance_control(void)//5ms
{
    count_Y_out++;
    count_Y_speed++;

//Gyro_roll 角速度，x轴指向自行车正前方
    static float oldOutData0;
    float nowData0,nowOutData0,a0;
    a0=0.90;
    nowData0 = Average.Gyro_roll;
    nowOutData0 = a0 * nowData0  + (1.0 - a0) * oldOutData0;
    oldOutData0 = nowOutData0;
    PID_Gyro_roll = MY_KalmanFilter(&Kgyro,nowOutData0);
//roll角度 实际上对应自行车横向
    static float oldOutData1;
    float nowData1,nowOutData1,a1;
    a1=0.90;
    nowData1 = Average.Roll;
    nowOutData1 = a1 * nowData1  + (1.0 - a1) * oldOutData1;
    oldOutData1 = nowOutData1;
    PID_roll = MY_KalmanFilter(&Kangle,nowOutData1);
//动量轮转速 PID_Speed
    static float oldOutData2 = 0;
    float nowData2,nowOutData2,a2;
    a2 = 0.95;
    nowData2 = speed_dll;   //speed_dll  foc测量得到的动量轮速度值
    nowOutData2 = a2 * nowData2  + (1.0 - a2) * oldOutData2;
    oldOutData2 = nowOutData2;
    PID_Speed = MY_KalmanFilter(&Kspeed,nowOutData2);

    //动量轮 速度外环40ms
    if(count_Y_speed >= frequency_Y_speed)
    {
        PID_Y_SpeedLoop.error = 0 - PID_Speed;
        PID_Y_SpeedLoop.integral_error += PID_Y_SpeedLoop.error;

        if(PID_Y_SpeedLoop.integral_error>PID_Y_SpeedLoop.integral_max)//限幅
            PID_Y_SpeedLoop.integral_error=PID_Y_SpeedLoop.integral_max;
        if(PID_Y_SpeedLoop.integral_error<-PID_Y_SpeedLoop.integral_max)
            PID_Y_SpeedLoop.integral_error=-PID_Y_SpeedLoop.integral_max;

        PID_Y_SpeedLoop.output = PID_Y_SpeedLoop.KP * PID_Y_SpeedLoop.error
                               + PID_Y_SpeedLoop.KI * PID_Y_SpeedLoop.integral_error
                               + PID_Y_SpeedLoop.KD * (PID_Y_SpeedLoop.error - PID_Y_SpeedLoop.last_error);

        PID_Y_SpeedLoop.last_error = PID_Y_SpeedLoop.error;//更新error

        if(PID_Y_SpeedLoop.output > PID_Y_SpeedLoop.max)//限幅
            PID_Y_SpeedLoop.output = PID_Y_SpeedLoop.max;
        if(PID_Y_SpeedLoop.output < -PID_Y_SpeedLoop.max)
            PID_Y_SpeedLoop.output = -PID_Y_SpeedLoop.max;

        count_Y_speed = 0;
    }
    //角度环 20ms
    if(count_Y_out >= frequency_Y_out)
    {
        //最终误差 = 期望 - 反馈
//        PID_Y_OutLoop.error = (Balance_roll + dynamic_angle.output + velocity_angle.output) - (PID_roll + PID_Y_SpeedLoop.output);//Servo_angle+ PID_Z_Servoloop.output
//        PID_Y_OutLoop.error = (Balance_roll + velocity_angle.output) - (PID_roll + PID_Y_SpeedLoop.output);//仅实现平衡  hcc8.24
        PID_Y_OutLoop.error = (Balance_roll + dynamic_angle.output) - (PID_roll + PID_Y_SpeedLoop.output);//仅实现平衡  hcc 25.12.2
//        PID_Y_OutLoop.error = (Balance_roll) - (PID_roll);//仅实现平衡  hcc 25.12.2

        //PID_Y_OutLoop.output这个用作给Odrive发送的    动量轮 速度指令
//        PID_Y_OutLoop.output = PID_Y_OutLoop.KP * PID_Y_OutLoop.error
//                             + PID_Y_OutLoop.KD * PID_Gyro_roll;    //(PID_Y_OutLoop.error - PID_Y_OutLoop.last_error);
        /*下边式子根据理论推导修改了微分项的符号：以达到在调参时p,d两个参数全为正数的效果*/
        PID_Y_OutLoop.output = PID_Y_OutLoop.KP * PID_Y_OutLoop.error
                             - PID_Y_OutLoop.KD * PID_Gyro_roll;    //(PID_Y_OutLoop.error - PID_Y_OutLoop.last_error);

        PID_Y_OutLoop.last_error = PID_Y_OutLoop.error;

        if(PID_Y_OutLoop.output > PID_Y_OutLoop.max)//限幅
            PID_Y_OutLoop.output = PID_Y_OutLoop.max;
        if(PID_Y_OutLoop.output < -PID_Y_OutLoop.max)
            PID_Y_OutLoop.output = -PID_Y_OutLoop.max;

        count_Y_out = 0;
    }
}

void protect(void)
{
    if(fabs(PID_roll - Balance_roll) > 10 || fabs(PID_Speed) > 50)
    {
        Dll_enable = 0;

        if(fabs(PID_roll - Balance_roll) > 10){ test_flag = 1;  test_data = fabs(PID_roll - Balance_roll);}
        else if(fabs(PID_Speed) > 50) {test_flag = 2;   test_data = PID_Speed;}
    }
    if(!Dll_enable)
    {
        FOC_Torque_Input=0;
        FOC_Speed_Input=0;
    }
}
