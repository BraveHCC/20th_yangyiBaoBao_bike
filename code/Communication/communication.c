#include"communication.h"

unsigned char ReadBuff0[512];
char Usart2_Rec_Fini_Flag=0;//串口接收完成标志位

//int Servo_Angle = 0;
float Liner_X = 0;

//使用遥控器
void Telecontrol(void)
{
    char *start;
    char numbers[2][10];
    uint8_t count = 0;
    //判断ReadBuff0中是否存在一个小字符串”1023A:“
    if((start =strstr((const char *)ReadBuff0,"1023A:"))!= NULL)
    {
         start +=6;//数组下标移动到1023A:后
         while (count < 2)
         {
             //判断是否为数字（包括负号）
             if (*start == '-' || (*start >= '0' && *start <= '9'))
             {
                 int i = 0;
                 while ((*start >= '0' && *start <= '9') || *start == '-')
                 {
                     numbers[count][i++] = *start++;
                 }
                 numbers[count][i] = '\0';
                 count++;
             }
             else
             {
                 start++;
             }
         }
         Servo_angle = (((float)atoi(numbers[0]))*(0.200) > 20) ? 20 : (((float)atoi(numbers[0]))*(0.200)<-20) ? -20:((float)atoi(numbers[0]))*(0.200);
//             Servo_angle *= 0.20000;
//         Servo_angle = (Servo_angle > 20) ? 20 : (Servo_angle < -20) ? -20 : Servo_angle;
         Liner_X = ((float)strtof(numbers[1],NULL))*(-0.0400);
//             Liner_X *= -0.0400;
         printf("A:%f,L:%f\r\n",Servo_angle,Liner_X);
    }
    else
    {
        printf("帧头未找到！\n");
    }
}

//unsigned char buf0;
//void Uart_Read(void)
//{
//    static int num0;
//    buf0 = uart_read_byte(UART_2);
//    if(num0 ==0 && buf0 == '1')
//    {
//        ReadBuff0[num0] = buf0;
//        num0++;
//    }
//    else if(num0 == 1 && buf0 == '0')
//    {
//        ReadBuff0[num0] = buf0;
//        num0++;
//    }
//    else if(num0 == 2 && buf0 == '2')
//    {
//        ReadBuff0[num0] = buf0;
//        num0++;
//    }
//    else if(num0 == 3 && buf0 == '3')
//    {
//        ReadBuff0[num0] = buf0;
//        num0++;
//    }
//    else if(num0 > 3 && ReadBuff0[0] == '1' && ReadBuff0[1] == '0' && ReadBuff0[2] == '2' && ReadBuff0[3] == '3' && num0 < 70)
//    {
//        ReadBuff0[num0] = buf0;
//        num0++;
//        if(ReadBuff0[num0 -1] == '4' && ReadBuff0[num0-2] == '0' && ReadBuff0[num0-3] == '2' && ReadBuff0[num0-4] == '1')
//        {
//            printf("%d\r\n",num0);
//            num0 = 0;
//            Usart2_Rec_Fini_Flag = 1;
//        }
//    }
//    else    //不满足，舍弃一帧数据
//    {
//        num0 = 0;
//    }
//}
unsigned char buf0;

void Uart_Read(void)
{

    static int num0;

    // 使用官方提供的查询式接收接口，避免在中断中阻塞等待
    if(0 == uart_query_byte(UART_2, &buf0))
    {
        // 本次没有数据可读，直接返回
        return;
    }

    if(num0 == 0 && buf0 == '1')
    {
        ReadBuff0[num0] = buf0;
        num0++;
    }
    else if(num0 == 1 && buf0 == '0')
    {
        ReadBuff0[num0] = buf0;
        num0++;
    }
    else if(num0 == 2 && buf0 == '2')
    {
        ReadBuff0[num0] = buf0;
        num0++;
    }
    else if(num0 == 3 && buf0 == '3')
    {
        ReadBuff0[num0] = buf0;
        num0++;
    }
    else if(num0 > 3
            && ReadBuff0[0] == '1'
            && ReadBuff0[1] == '0'
            && ReadBuff0[2] == '2'
            && ReadBuff0[3] == '3'
            && num0 < 70)
    {
        ReadBuff0[num0] = buf0;
        num0++;

        Usart2_Rec_Fini_Flag = 1;      // 标志位置位逻辑不变

//        printf("IN1");
        // 帧尾检测逻辑保持不变：... 1 2 0 4 结束
//        if( ReadBuff0[num0 - 1] == '4'
//         && ReadBuff0[num0 - 2] == '0'
//         && ReadBuff0[num0 - 3] == '2'
//         && ReadBuff0[num0 - 4] == '1')
//        {
//            printf("%d\r\n", num0);
//            num0 = 0;
//            Usart2_Rec_Fini_Flag = 1;      // 标志位置位逻辑不变
//        }
    }
    else    // 不满足，舍弃一帧数据
    {
        num0 = 0;
    }
}





void IPC_UART_init(void)
{
    uart_init(IPC_UART,115200,IPC_UART_TX_PIN,IPC_UART_RX_PIN);
    uart_rx_interrupt(IPC_UART, 1);
}
