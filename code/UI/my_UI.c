#include "zf_common_headfile.h"

int flag_UI_state = 0;
float None = 0;
uint16 page_id[2];

uint16 label_id[Line_max1];

struct Parameter_Adjust PAUI[Page_max][Line_max] = {
//1
        {
                {"Y_Inner.P\0", &PID_Y_InnerLoop.KP, 0.1},
                {"Y_Inner.I\0", &PID_Y_InnerLoop.KI, 0.001},
                {"Y_Out.P\0",&PID_Y_OutLoop.KP, 0.0250},
                {"Y_Out.D\0", &PID_Y_OutLoop.KD, 0.0250},
                {"Y_Speed.P\0", &PID_Y_SpeedLoop.KP,0.000250},
                {"Y_Speed.I\0", &PID_Y_SpeedLoop.KI, 0.000010},
                {"Y_Speed.D\0", &PID_Y_SpeedLoop.KD, 0.0001},
//                {"Zera_angle\0", &Balance_roll, 0.1},

                {"B_roll\0", &Balance_roll, 0.01},

//                {"S_OUTput\0", &PID_Y_SpeedLoop.output, 0.01},
        },
//2
        {
                {"T_Servo.P\0", &PID_Z_Servoloop.KP, 1},
                {"T_Servo.D\0", &PID_Z_Servoloop.KD, 0.1},
                {"T_dyna.P\0",&dynamic_angle.KP, 0.0001},
                {"T_dyna.D\0", &dynamic_angle.KD, 0.00001},
                {"T_Velo.P\0",&velocity_angle.KP, 0.0001},
//                {"T_Velo.D\0", &velocity_angle.KD, 0.00001},//    pwm_set_duty( Servo_PIN, (uint32)steer_duty);
                {"duty_test\0", &duty_test, 5},
                {"\0", &None, 0},
                {"\0",&None, 0},
        },

};

char MenuName[MENU_Line_max][20] = {"1.Balance UI\0", "2.Turn UI\0", };

void UI_MENU (void)
{
    if (key_flag > MENU_Line_max)
        key_flag = 0;
    if (key_flag < 0)
        key_flag = MENU_Line_max;

    for (char menu_line = 0; menu_line < MENU_Line_max; menu_line++)
    {
        if (menu_line == (key_flag - 1))
        {
//            ips200_set_color(RGB565_BLACK,RGB565_WHITE);
//            ips200_show_string(0,16*(menu_line),MenuName[menu_line]);
            ips200pro_set_color(label_id[menu_line], COLOR_FOREGROUND, RGB565_BLACK);
            ips200pro_set_color(label_id[menu_line], COLOR_BACKGROUND, RGB565_WHITE);
            ips200pro_label_show_string(label_id[menu_line], MenuName[menu_line]);
        }
        else
        {
//            ips200_set_color(RGB565_WHITE,RGB565_BLACK);
//            ips200_show_string(0,16*(menu_line),MenuName[menu_line]);
            ips200pro_set_color(label_id[menu_line], COLOR_BACKGROUND, RGB565_BLACK);
            ips200pro_set_color(label_id[menu_line], COLOR_FOREGROUND, RGB565_WHITE);
            ips200pro_label_show_string(label_id[menu_line], MenuName[menu_line]);
        }

    }

}

void UI_PARA ()
{
    information_show();
    page_flag = 0;
    if (key_flag > Line_max)
        key_flag = 0;
    if (key_flag < 0)
        key_flag = Line_max;

    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[0], COLOR_BACKGROUND, RGB565_BLACK);
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[1], COLOR_BACKGROUND, RGB565_BLACK);
    //选中反色 (变量名)
    for (char i = 0; i < Line_max; i++)
    {
        if (i == (key_flag - 1))
        {

            ips200pro_set_color(label_id[i + first_line], COLOR_FOREGROUND, RGB565_BLACK);
            ips200pro_set_color(label_id[i + first_line], COLOR_BACKGROUND, RGB565_WHITE);
            ips200pro_label_printf(label_id[i + first_line], "%s:%.6f", PAUI[page_flag][i].valueName,
                    *PAUI[page_flag][i].value);

        }
        else
        {

            ips200pro_set_color(label_id[i + first_line], COLOR_FOREGROUND, RGB565_WHITE);
            ips200pro_set_color(label_id[i + first_line], COLOR_BACKGROUND, RGB565_BLACK);
            ips200pro_label_printf(label_id[i + first_line], "%s:%.6f", PAUI[page_flag][i].valueName,
                    *PAUI[page_flag][i].value);

        }
    }

    key_scan();
}

void UI_Turn (void)
{
    information_show();
    page_flag = 1;
    if (key_flag > Line_max)
        key_flag = 0;
    if (key_flag < 0)
        key_flag = Line_max;
    ips200pro_set_color(label_id[0], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[0], COLOR_BACKGROUND, RGB565_BLACK);
    ips200pro_set_color(label_id[1], COLOR_FOREGROUND, RGB565_WHITE);
    ips200pro_set_color(label_id[1], COLOR_BACKGROUND, RGB565_BLACK);
    //选中反色 (变量名)
    for (char i = 0; i < Line_max; i++)
    {
        if (i == (key_flag - 1))
        {
//                ips200_set_color(RGB565_BLACK,RGB565_WHITE);
//                ips200_show_string(0,16*(i+first_line),PAUI[page_flag][i].valueName);
            ips200pro_set_color(label_id[i + first_line], COLOR_FOREGROUND, RGB565_BLACK);
            ips200pro_set_color(label_id[i + first_line], COLOR_BACKGROUND, RGB565_WHITE);
//                ips200pro_label_show_string(label_id[i+first_line], PAUI[page_flag][i].valueName);
            ips200pro_label_printf(label_id[i + first_line], "%s:%.6f", PAUI[page_flag][i].valueName,
                    *PAUI[page_flag][i].value);

        }
        else
        {
//                ips200_set_color(RGB565_WHITE,RGB565_BLACK);
//                ips200_show_string(0,16*(i+first_line),PAUI[page_flag][i].valueName);
            ips200pro_set_color(label_id[i + first_line], COLOR_FOREGROUND, RGB565_WHITE);
            ips200pro_set_color(label_id[i + first_line], COLOR_BACKGROUND, RGB565_BLACK);
//                ips200pro_label_show_string(label_id[i+first_line], PAUI[page_flag][i].valueName);
            ips200pro_label_printf(label_id[i + first_line], "%s:%.6f", PAUI[page_flag][i].valueName,
                    *PAUI[page_flag][i].value);

        }
    }

    key_scan();
}

void UI (void)
{
    if (Dll_enable)
    {
        switch (flag_UI_state)
        {
            case 0 :
                UI_MENU();
                break;
            case 1 :
                UI_PARA();
                break;
            case 2 :
                UI_Turn();
                break;
            default :
                ips200_clear();
                break;
        }
        key_scan();
    }else
    {
        ips200_clear();
        ips200pro_label_printf(label_id[7], "STOP");
        ips200pro_set_color(label_id[7], COLOR_FOREGROUND, RGB565_WHITE);
        while (gpio_get_level(Key_PRESS));
        system_delay_ms(300);
        integral_clear();
        ips200_clear();
        Dll_enable = 1;
    }
}

void information_show (void)
{
    if (flag_UI_state == 1)
    {

//        PID_Y_OutLoop.output

        ips200pro_label_printf(label_id[0], "G_roll:%.2f",  Average.Gyro_roll);                       //滤波后   roll角速度
        ips200pro_label_printf(label_id[1], "Roll:%.2f",    Average.Roll);  //                           //滤波后   roll角度
        ips200pro_label_printf(label_id[2], "FOC_Input:%.2f", FOC_Torque_Input);                            //滤波后   动量轮转速
        ips200pro_label_printf(label_id[3], "I_output:%.2f",   PID_Y_SpeedLoop.output);
        ips200pro_label_printf(label_id[4], "O_output:%.2f",   PID_Y_OutLoop.output);
        ips200pro_label_printf(label_id[5], "speed_dll:%.2f",   speed_dll);
        ips200pro_label_printf(label_id[6], "speed_I:%.2f",   PID_Y_SpeedLoop.integral_error);
    }
    else if (flag_UI_state == 2)
    {
        ips200pro_label_printf(label_id[0], "2.Turn UI\0");

        ips200pro_label_printf(label_id[1], "Gyaw:%.2f", Turn_Gyaw);

        ips200pro_label_printf(label_id[2], "Vout:%.2f", velocity_angle.output);

        ips200pro_label_printf(label_id[3], "Servout:%.2f", PID_Z_Servoloop.output);

        ips200pro_label_printf(label_id[4], "Dynaout:%.2f", dynamic_angle.output);

        ips200pro_label_printf(label_id[5], "Speed:%.2f", Liner_X);

        ips200pro_label_printf(label_id[6], "SMAngle:%.2f", Smooth_angle);

        ips200pro_label_printf(label_id[7], "roll:%.2f", PID_roll);
    }
}

void my_ui_init (void)
{
    //液晶屏初始化
    page_id[0] = ips200pro_init("BaoBao", IPS200PRO_TITLE_RIGHT, 30);
    // 设置全局字体为16号
    ips200pro_set_default_font(FONT_SIZE_16);

    ips200pro_set_color(page_id[0], COLOR_BACKGROUND, RGB565_BLACK);

    label_id[0] = ips200pro_label_create(0, 0, 200, 20);  // 第一个标签
    label_id[1] = ips200pro_label_create(0, 20, 200, 20);  // 第二个标签
    label_id[2] = ips200pro_label_create(0, 40, 200, 20);  // 第三个标签
    label_id[3] = ips200pro_label_create(0, 60, 200, 20);  // 第四个标签
    label_id[4] = ips200pro_label_create(0, 80, 200, 20);  // 第五个标签
    label_id[5] = ips200pro_label_create(0, 100, 200, 20);  // 第六个标签
    label_id[6] = ips200pro_label_create(0, 120, 250, 20);  // 第七个标签
    label_id[7] = ips200pro_label_create(0, 140, 250, 20);  // 第八个标签
//    label_id[8] = ips200pro_label_create(120, 0, 120, 20);  // 第一个标签
//    label_id[9] = ips200pro_label_create(120, 20, 120, 20);  // 第二个标签
//    label_id[10] = ips200pro_label_create(120, 40, 120, 20);  // 第三个标签
//    label_id[11] = ips200pro_label_create(120, 60, 120, 20);  // 第四个标签
//    label_id[12] = ips200pro_label_create(120, 80, 120, 20);  // 第五个标签
//    label_id[13] = ips200pro_label_create(120, 100, 120, 20);  // 第六个标签
//    label_id[14] = ips200pro_label_create(120, 120, 120, 20);  // 第七个标签
//    label_id[15] = ips200pro_label_create(120, 140, 120, 20);  // 第八个标签
    label_id[8] = ips200pro_label_create(0, 160, 200, 20);  // 第九个标签
    label_id[9] = ips200pro_label_create(0, 180, 200, 20);  // 第十个标签
    label_id[10] = ips200pro_label_create(0, 200, 200, 20);  // 第十一个标签
    label_id[11] = ips200pro_label_create(0, 220, 200, 20);  // 第十二个标签
    label_id[12] = ips200pro_label_create(0, 240, 200, 20);  // 第十三个标签
    label_id[13] = ips200pro_label_create(0, 260, 200, 20);  // 第十四个标签
    label_id[14] = ips200pro_label_create(0, 280, 200, 20);  // 第十五个标签
    label_id[15] = ips200pro_label_create(0, 300, 200, 20);  // 第十六个标签

}
