#include "zf_common_headfile.h"

unsigned char tail[4] = {0x00, 0x00, 0x80, 0x7f};

void UART_INIT(void)
{
    wireless_uart_init();
}

void VOFA_write_byte(const uint8 dat)
{
    wireless_uart_send_byte(dat);
}

void VOFA_write_float( float dat)
{
    FLOAT_BYTE vofa_dat;
    uint8 vofa_i;

    vofa_dat.floatData = dat;
    for(vofa_i=0;vofa_i<4;vofa_i++)
    {
        VOFA_write_byte(vofa_dat.byteData[vofa_i]);
    }
}

void VOFA_write_int( int dat)
{
    FLOAT_BYTE vofa_dat;
    uint8 vofa_i;

    vofa_dat.floatData = (float)dat;
    for(vofa_i=0;vofa_i<4;vofa_i++)
    {
        VOFA_write_byte(vofa_dat.byteData[vofa_i]);
    }
}

void Just_end(void)
{
    uint8 vofa_i;

    for(vofa_i=0;vofa_i<4;vofa_i++)
    {
        VOFA_write_byte(tail[vofa_i]);
    }
}


void VOFA_Show(void)
{
    if(Dll_enable)
    {
//        VOFA_write_float(PID_Gyro_roll);
////        VOFA_write_float(Balance_roll);
        VOFA_write_float(PID_roll);
//        VOFA_write_float(PID_Speed);
//        VOFA_write_float(Smooth_angle);
//        VOFA_write_float(Servo_angle);
//        VOFA_write_float(CH100.Gyro_roll);
//        VOFA_write_float(CH100.Roll);
//        VOFA_write_float(speed_dll);
        VOFA_write_float(Balance_roll + dynamic_angle.output);

        Just_end();
    }

}
