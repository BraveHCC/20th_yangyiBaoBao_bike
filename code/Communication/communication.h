#ifndef _COMMUNICATION_H
#define _COMMUNICATION_H

#include"zf_common_headfile.h"
//# 和上位机进行通信
#define IPC_UART UART_2
#define IPC_UART_RX_PIN UART2_RX_P33_8
#define IPC_UART_TX_PIN UART2_TX_P33_9

extern unsigned char ReadBuff0[512];
extern char Usart2_Rec_Fini_Flag;//串口接收完成标志位

//extern int Servo_Angle;
extern float Liner_X;

void Telecontrol(void);
void Uart_Read(void);
void IPC_UART_init(void);

#endif
