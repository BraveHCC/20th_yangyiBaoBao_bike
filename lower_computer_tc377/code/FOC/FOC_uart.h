#ifndef _FOC_UART
#define _FOC_UART


#include "zf_common_headfile.h"

#define FOC_RX_BUF_LEN  32   // 按需要改大一点

//调试foc使用2025.8.26
extern float Current_FOC_Speed;
//调试foc使用2025.8.26


#define FOC_UART UART_1
#define FOC_UART_TX       UART1_TX_P02_2//UART1_TX_P02_2//UART2_TX_P10_5// UART1_TX_P15_4    //
#define FOC_UART_RX       UART1_RX_P02_3//UART2_RX_P10_6// UART1_RX_P15_5    //
#define FOC_UART_BAUD   115200

//选择哪个电机输出
#define Motor0  0
#define Motor1  1

extern float FOC_Speed_Input;
extern float FOC_Torque_Input;
extern char uart_date;
extern float speed_dll;

void FOC_uart_init(void);
void FOC_Velocity_Read(void);
int FOC_Velocity(int motor,float Velocity);
int FOC_Torque(int motor, float Torque);
void FOC_uart_callback(void);
void FOC_uart_clear(void);
void FOC_control(void);
float StringToFloat(char p[]);


#endif
