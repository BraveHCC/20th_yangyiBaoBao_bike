/*
 * vofa.h
 *
 *  Created on: Oct 23, 2022
 *      Author: qkk
 */

#ifndef _WIRELESS_UART_H
#define _WIRELESS_UART_H

#include "zf_common_headfile.h"

typedef union
{
    float floatData;
    unsigned char byteData[4];
}FLOAT_BYTE;

void UART_INIT          (void);
void VOFA_write_byte    (const uint8 dat);
void VOFA_write_float   (float dat);
void VOFA_write_int     (int dat);
void Just_end           (void);
void VOFA_Show          (void);

#endif /* VOFA_H_ */
