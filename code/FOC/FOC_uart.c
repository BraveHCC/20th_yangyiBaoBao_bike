#include "FOC_uart.h"
float FOC_Speed_Input = 0;
float FOC_Torque_Input = 0;
unsigned char m_serialsendflag;   // 串口发送标志位，0或1表示当前串口是否在发送数据
float speed_dll;                  // FOC速度环的测量值/估计值
//-------------------------------------------------------------------------------------------------------------------
//  @brief      FOC控制函数
//  @param      NULL
//  @return     void
//  @since
//  Sample usage:
//  @note
//-------------------------------------------------------------------------------------------------------------------
void FOC_control (void)
{
//    protect();
    if (Dll_enable)
    {
        //正数逆时针，负数顺时针，从车尾朝前看
        FOC_Torque_Input =  PID_Y_OutLoop.output + Dead_Torque;
//        FOC_Torque_Input = 2;
        FOC_Torque(1, FOC_Torque_Input);

        printf("%f\n",FOC_Torque_Input);

        if ((gpio_get_level(DIP_SWITCH_1) == 0)){   //单纯测试平衡，给后轮速度为0
            FOC_Velocity(0, Liner_X);
        }else{
            FOC_Velocity(0, 0);
        }
    }
    else
    {
        FOC_Velocity(0, 0);
        FOC_Torque(1, 0);
    }
    FOC_Velocity_Read();
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      FOC串口初始化
//  @param      NULL
//  @return     void
//  @since
//  Sample usage:FOC_uart_init();
//  @note
//-------------------------------------------------------------------------------------------------------------------
void FOC_uart_init (void)
{
    uart_init(FOC_UART, FOC_UART_BAUD, FOC_UART_TX, FOC_UART_RX);  //初始化FOC串口波特率与引脚
    uart_rx_interrupt(FOC_UART, 1);
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      速度控制
//  @param      Velocity: 目标转速（单位：？，具体看你的驱动要求，可能是 rps 或 rpm）
//  @return     无
//  @since
//  Sample usage: FOC_Velocity(0, 3);   // 控制 0 号电机转速为 3
//  @note
//-------------------------------------------------------------------------------------------------------------------
int FOC_Velocity (int motor, float Velocity)
{
    char buff[30];

    sprintf(buff, "v %d %.4f 0.1\n", motor, Velocity);

    size_t length = strlen(buff);

    uart_putbuff(FOC_UART, (uint8* )&buff[0], length);

    return 0;
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      转矩控制（FOC电机控制）
//  @param      Torque: 目标转矩（正负表示方向，数值大小表示大小）
//  @return
//  @since
//  Sample usage:
//  @note
//-------------------------------------------------------------------------------------------------------------------
int FOC_Torque (int motor, float Torque)
{
    char buff[30];
    sprintf(buff, "c %d %.4f\n", motor, Torque);

    size_t length = strlen(buff);

    uart_putbuff(FOC_UART, (uint8* )&buff[0], length);
    return 0;

}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      读取FOC速度值    向odrive发送读取速度的请求指令
//  @param      Command_Velocity_Read:读取FOC速度值命令
//  @return
//  @since
//  Sample usage:FOC_Velocity_Read();
//  @note
//      这是发送给FOC驱动器的ODrive协议命令      主控MCU → UART发送命令 → FOC驱动器 → 处理命令 → 返回速度数据
//-------------------------------------------------------------------------------------------------------------------
void FOC_Velocity_Read (void)
{
//    char Command_Velocity_Read[] = "r axis0.encoder.vel_estimate\n";
    char Command_Velocity_Read[] = "r axis1.encoder.vel_estimate\n";
    size_t length = strlen(Command_Velocity_Read);

    uart_putbuff(FOC_UART, (uint8* )&Command_Velocity_Read[0], length);

    printf("r_send");
}
//-------------------------------------------------------------------------------------------------------------------
//  @brief      FOC串口中断回调函数 处理接收到的速度数据  获取速度数据用于动量轮的闭环
//  @param      void
//  @return     void
//  @since
//  Sample usage:FOC_uart_callback();
//  @note       在串口中断服务函数中调用 处理FOC返回的1个速度数据
//-------------------------------------------------------------------------------------------------------------------
char FOC_rx_buffer[20];
unsigned char recvcount = 0;
unsigned char recvflag = 0;
float Current_FOC_Speed = 0;
char uart_date;
void FOC_uart_callback (void)
{
    if (uart_query_byte(FOC_UART, (uint8*) &uart_date))
    {
        if (recvflag == 0)
        {
            if (uart_date == 'c')  //接收到速度数据的前导字符
            {
                recvflag = 1;
//                printf("success\n");
            }
            recvcount = 0;
        }
        if (recvflag == 1)
        {
            FOC_rx_buffer[recvcount] = uart_date;
            recvcount = recvcount + 1;
        }
        if ((recvflag == 1) && (FOC_rx_buffer[recvcount] == '!'))  //"!"
        {
            Current_FOC_Speed = StringToFloat(FOC_rx_buffer);


            if (fabs(Current_FOC_Speed) < 250)
                speed_dll = Current_FOC_Speed;
            else
                speed_dll = 0;
            recvflag = 0;
            recvcount = 0;
            FOC_uart_clear();
        }
    }
}



/*这个是用来测试串口有没有接收到信息的*/
//void FOC_uart_callback(void)
//{
//    uint8 uart_data;
////尝试从串口读取一个字节，如果没有读到，就直接退出函数。
////    printf("success\n");
//    printf("succes_hcc 1 \n");
//    if (!uart_query_byte(FOC_UART, &uart_data))
//        return;
//    printf("succes_hcc 2 \n");
//    // 直接转发到调试串口 / printf 输出
//    printf("%c\n", uart_data);
////    printf("success\n");
////    debug_uart_putchar(uart_data);   // 或者 printf("%c", uart_data);
//}




//-------------------------------------------------------------------------------------------------------------------
//  @brief     将字符串转化为数据(包含小数)
//  @param
//  @return
//  @since      v1.0
//  Sample usage:StringToFloat(FOC_rx_buffer);
//  @note       在imu_data_decode_ch100中已经存在这个函数 了
//-------------------------------------------------------------------------------------------------------------------
float StringToFloat (char p[])
{
    uint16 i = 0, j = 0, t = 0;
    float temp = 0;
    float minus = 1;
    for (; i < 19; i++)
    {
        if (((p[i] - '0') >= 0 && (p[i] - '0') <= 9) || p[i] == '.')  //是数字或者小数点
        {
            if (p[i] == '.') //判断小数点存在的位置
            {
                t = 1;  //小数点存在标志
                j = i;  //记下小数点存在的位置
            }
            else
            {
                if (t) //如果在小数点后面
                    temp = (double) (p[i] - '0') / pow(10, (i - j)) + temp; //改为小数
                else
                    //在小数点前面
                    temp = (double) (p[i] - '0') + temp * 10;
            }
        }
        if (p[i] == '-')
            minus = -1;
    }
    return minus * temp;
}

//float StringToFloat (char p[])
//{
//    uint16 i = 0, j = 0, t = 0;
//    float temp = 0;
//    float minus = 1.0f;
//
//    for (i = 0; i < 19 && p[i] != '\0'; i++)   // ⭐ 加上 p[i] != '\0'
//    {
//        if ((((p[i] - '0') >= 0) && ((p[i] - '0') <= 9)) || (p[i] == '.'))
//        {
//            if (p[i] == '.')
//            {
//                t = 1;
//                j = i;
//            }
//            else
//            {
//                if (t)
//                    temp = (float)(p[i] - '0') / (float)pow(10.0f, (float)(i - j)) + temp;
//                else
//                    temp = (float)(p[i] - '0') + temp * 10.0f;
//            }
//        }
//
//        if (p[i] == '-')
//            minus = -1.0f;
//    }
//
//    return minus * temp;
//}




//-------------------------------------------------------------------------------------------------------------------
//  @brief      FOC串口清除接收缓冲区
//  @param
//  @return
//  @since      v1.0
//  Sample usage:FOC_uart_clear();
//  @note
//-------------------------------------------------------------------------------------------------------------------
void FOC_uart_clear (void)
{
    memset(FOC_rx_buffer, 0, sizeof(FOC_rx_buffer) - 1);
}
