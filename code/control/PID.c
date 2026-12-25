#include <PID.h>

int  Dll_enable = 0;
/*位置式PID
*pwm=Kp*e(k)+Ki*∑e(k)+Kd[e（k）-e(k-1)]
*setvalue : 设置值（期望值）
*actualvalue: 实际值
*由于全量输出，每次输出均与过去状态有关，计算时要对ek累加，计算量大
*/
float PID_location(float setvalue, float actualvalue, struct pid_Loc_controler *PID)
{
    //计算误差
    PID->error =setvalue-actualvalue;

    //计算累计误差值
    PID->integral_error += PID->error;

    //积分限幅
    if(PID->KI != 0)
    {
        if(PID->integral_error > PID->integral_max)
            PID->integral_error = PID->integral_max;

        if(PID->integral_error < -PID->integral_max)
            PID->integral_error = -PID->integral_max;
    }

    //计算输出
    PID->output = PID->KP * PID->error
                + PID->KI * PID->integral_error
                + PID->KD * (PID->error - PID->last_error);

    //更新误差
    PID->last_error = PID->error;


    //输出限幅
    if(PID->output < -PID->max)
        PID->output = -PID->max;
    if(PID->output > PID->max)
        PID->output = PID->max;//PID->out限幅
    return PID->output;

}

/*增量式PID
*pidout+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
*setvalue : 设置值（期望值）
*actualvalue: 实际值
*/
float PID_increment(float setvalue, float actualvalue, struct pid_Inc_controler *PID)

{
    PID->error = setvalue-actualvalue;

    PID->output +=
                     PID->KP * (PID->error - PID->error1)
                   + PID->KI * PID->error
                   + PID->KD * (PID->error - 2*PID->error1 + PID->error2);

    PID->error2 = PID->error1;
    PID->error1 = PID->error;

    //输出限幅
    if(PID->output < -PID->max)
        PID->output = -PID->max;
    if(PID->output > PID->max)
        PID->output = PID->max;

    return PID->output;
}

float low_filter(float inData,float p)
{
    static float outData;
    outData = p * inData + (1 - p) * outData;
    return outData;
}

//清空各种缓存数据
void integral_clear(void)
{
    //速度清零
    speed_dll = 0;
    Current_FOC_Speed = 0;
    //积分清零
    PID_Y_SpeedLoop.integral_error = 0;
    PID_Y_InnerLoop.integral_error = 0;
    //PID输出清零
    FOC_Torque_Input = 0;
    PID_Y_SpeedLoop.output = 0;
    //舵机角度清零
    Servo_angle = 0;
    //前行速度清零
    Liner_X = 0;
}
