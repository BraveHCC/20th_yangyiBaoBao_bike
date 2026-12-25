#include  "test.h"

int flag_test = 0;
uint32 test_time = 0;
int ch100_rx_flag = 0;
uint32 duty_test = 0;


float SmoothFilter(float input, int window_size)
{
    // 静态变量用来保存历史数据和状态
    static float buf[SMOOTH_MAX_WINDOW];
    static int   size  = 0;     // 当前窗口长度
    static int   index = 0;     // 当前写入位置
    static int   count = 0;     // 已填充的数据个数（<= size）
    static float sum   = 0.0f;  // 当前窗口内数据和

    int i;

    // 1. 限制窗口长度范围
    if (window_size < 1) {
        window_size = 1;
    } else if (window_size > SMOOTH_MAX_WINDOW) {
        window_size = SMOOTH_MAX_WINDOW;
    }

    // 2. 如果窗口长度改变了，重新初始化缓存
    if (window_size != size) {
        size  = window_size;
        index = 0;
        count = 0;
        sum   = 0.0f;
        for (i = 0; i < SMOOTH_MAX_WINDOW; i++) {
            buf[i] = 0.0f;
        }
    }

    // 3. 更新滑动窗口
    if (count < size) {
        // 窗口未填满，直接追加
        sum += input;
        buf[index] = input;
        index++;
        count++;
        if (index >= size) {
            index = 0;
        }
    } else {
        // 窗口已满，减去最老的，加入最新的
        sum -= buf[index];
        sum += input;
        buf[index] = input;
        index++;
        if (index >= size) {
            index = 0;
        }
    }

    // 4. 返回当前平均值
    return sum / (float)count;
}


/**     舵机调试  电机
 *      2025.4.12   **/
//void steer_adjust(void)
//{
//    uint8_t key =  key_scan_num();
//    uint8_t steer_duty = 0;
//    if(key == 3) steer_duty += 5;
//    else if(key == 4) steer_duty -= 5;
//
//    pwm_set_duty( Servo_PIN, (uint32)steer_duty);
//
//}

//#define Key_UP                                P20_0
//#define Key_DOWN                              P20_3
//
//#define Key_LEFT                              P21_5
//#define Key_RIGHT                             P21_7
//
//#define Key_PRESS                             P20_2
//
//

//
///** 五向按键扫描  **/
//uint8_t key_scan_num(void)
//{
//    uint8_t Key_Num;
//    Key_Num = 0;
//    if(gpio_get_level(Key_UP)==0)
//    {
//        system_delay_ms(20);
//        if(gpio_get_level(Key_UP)==0){Key_Num=1;}    //up
//        system_delay_ms(20);
//        while(!gpio_get_level(Key_UP));
//    }
//    else if(gpio_get_level(Key_DOWN)==0)
//    {
//        system_delay_ms(20);
//        if(gpio_get_level(Key_DOWN)==0){Key_Num=2;}  //down
//        system_delay_ms(20);
//        while(!gpio_get_level(Key_DOWN));
//    }
//    else if(gpio_get_level(Key_LEFT)==0)
//    {
//        system_delay_ms(20);
//        if(gpio_get_level(Key_LEFT)==0){Key_Num=3;}   //LEFT
//        system_delay_ms(20);
//        while(!gpio_get_level(Key_LEFT));
//    }
//    else if(gpio_get_level(Key_RIGHT)==0)
//    {
//        system_delay_ms(20);
//        if(gpio_get_level(Key_RIGHT)==0){Key_Num=4;}   //RIGHT
//        system_delay_ms(20);
//        while(!gpio_get_level(Key_RIGHT));
//    }
//    else if(gpio_get_level(Key_PRESS)==0)
//    {
//        system_delay_ms(20);
//        if(gpio_get_level(Key_PRESS)==0){Key_Num=5;}   //PRESS
//        system_delay_ms(20);
//        while(!gpio_get_level(Key_PRESS));
//    }
//    return Key_Num;
//}
