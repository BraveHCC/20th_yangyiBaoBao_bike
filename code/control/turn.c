#include "turn.h"

float Smooth_angle;
float Servo_angle;
float Turn_Gyaw;
float Velocity;
uint8 count_Dangle = 0;
uint8 count_Vangle = 0;

void Servo_init(void)
{
    pwm_init(Servo_PIN,50,0);
//    pwm_init(ATOM0_CH3_P22_2,50,0);
}


void Servo_control(void)
{
    float Servo_duty;

    PID_location(Smooth_angle, 0, &PID_Z_Servoloop);//Smooth_angle：从nano获取的误差经过平滑处理之后

    Servo_duty = PID_Z_Servoloop.output + SERVO_MID_VALUE;

    Servo_duty = (Servo_duty > SERVO_MOTOR_L_MAX) ? SERVO_MOTOR_L_MAX
               : (Servo_duty < SERVO_MOTOR_R_MAX) ? SERVO_MOTOR_R_MAX
               : Servo_duty;
    if(!Dll_enable)
        Servo_duty =  SERVO_MID_VALUE;

    pwm_set_duty(Servo_PIN,Servo_duty);
}

void Dynamic_angle(void)
{
    count_Dangle++;

    if(count_Dangle >= frequency_Dangle)
      {

        dynamic_angle.error = MY_LowPassFilter(&Serve_Out,PID_Z_Servoloop.output,0.6);

        dynamic_angle.output = dynamic_angle.KP * PID_Z_Servoloop.error
                             + dynamic_angle.KD * (PID_Z_Servoloop.error - PID_Z_Servoloop.last_error);

        dynamic_angle.last_error = dynamic_angle.error;

          if(dynamic_angle.output > dynamic_angle.max)
              dynamic_angle.output = dynamic_angle.max;
          if(dynamic_angle.output < -dynamic_angle.max)
              dynamic_angle.output = -dynamic_angle.max;

          count_Dangle = 0;
      }
}

/**********hcc，8.23
Velocity_angle() 实现了一个 “速度-转弯补偿环”：

通过 gyro_z 获取转弯角速度。

与车速 Velocity 相乘，得到类似“离心力”的误差。

用 PD 控制器生成一个补偿输出 velocity_angle.output。

最终会加到主平衡环 PID_Y_OutLoop 里，让自行车在高速转弯时自动打动量轮，防止倾倒。
**********/
void Velocity_angle(void)
{
    count_Vangle++;

    Turn_Gyaw = MY_KalmanFilter(&Kyaw,MY_LowPassFilter(&V_angle,Average.Gyro_yaw,0.7));

    if(count_Vangle >= frequency_Vangle)
      {
        Velocity = MY_LowPassFilter(&X_V,YK_speed,0.6); //hcc，8.23，YK_speed应该是车辆行驶速度的体现

        velocity_angle.error = Turn_Gyaw * Velocity;    //速度Velocity越大惯性越大，所以与Velocity相乘，实现对应的更大的响应

        velocity_angle.output = velocity_angle.KP * velocity_angle.error
                              + velocity_angle.KD * (velocity_angle.error - velocity_angle.last_error);

        velocity_angle.last_error = velocity_angle.error;

          if(velocity_angle.output > velocity_angle.max)
              velocity_angle.output = velocity_angle.max;
          if(velocity_angle.output < -velocity_angle.max)
              velocity_angle.output = -velocity_angle.max;

          count_Vangle = 0;
      }
}

//对输入角度进行平滑处理，限制角度的变化速率，避免角度突变对系统（自行车的转向控制）造成冲击
float Smooth_Angle_Control(float Angle_In,float Propor)
{
    static float Angle_out = 0;
    static float Previous_Anlge = 0;

    if(Angle_In - Previous_Anlge > Propor)
        Angle_out += Propor;
    else if(Angle_In - Previous_Anlge < -Propor)
        Angle_out -= Propor;
    else
        Angle_out = Angle_In;

    Previous_Anlge = Angle_out;

    return MY_KalmanFilter(&KSooth,Angle_out);
}
