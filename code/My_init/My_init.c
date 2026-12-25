#include "My_init.h"


void init_cpu0(void)
{
    my_ui_init();

    if(wireless_uart_init())                                                    // 判断是否通过初始化
    {
        while(1)                                                                // 初始化失败就在这进入死循环
        {
        }
    }
    wireless_uart_send_byte('\r');
    wireless_uart_send_byte('\n');
    wireless_uart_send_string("SEEKFREE wireless uart demo.\r\n");              // 初始化正常 输出测试信息

    imu_data_decode_init();
    CH100_uart_init();
    keys_init();


    //中断
//    pit_ms_init(CCU60_CH0, 5);//5ms
//    pit_enable(CCU60_CH0);

//        pit_ms_init(CCU60_CH1, 5);//5ms
//        pit_enable(CCU60_CH1);
}
/*cpu1初始化*/
void init_cpu1(void)
{
//    init_TIM();
//    IPC_UART_init();


//    pit_ms_init(CCU61_CH0, 5);
//    pit_enable(CCU61_CH0);

//    pit_ms_init(CCU61_CH1, 2);
//    pit_enable(CCU61_CH1);

}
/*cpu2初始化*/
void init_cpu2(void)
{
    system_delay_ms(500);
    FOC_uart_init();

    Servo_init();       //舵机初始化

    pit_ms_init(CCU60_CH0, 5);//5ms
    pit_enable(CCU60_CH0);

    pit_ms_init(CCU60_CH1, 10);//5ms
    pit_enable(CCU60_CH1);
}
