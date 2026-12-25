/*
 * Pin_define.h
 *
 *  Created on: 2022年12月14日
 *      Author: HP
 */

#ifndef _PIN_DEFINE_H_
#define _PIN_DEFINE_H_

#include "zf_common_headfile.h"

#define SW1 P00_8
#define SW2 P00_6


//五向按键
//#define Key_UP                                P20_0
//#define Key_DOWN                              P20_3
//#define Key_LEFT                              P21_5
//#define Key_RIGHT                             P21_7
//#define Key_PRESS                             P20_2

//学习板按键定义
#define Key_UP                                P20_0
#define Key_DOWN                              P20_3

#define Key_LEFT                              P21_5
#define Key_RIGHT                             P21_7

#define Key_PRESS                             P20_2


#define DIP_SWITCH_1                          P00_8
#define DIP_SWITCH_2                          P00_6

#define Servo_PIN   ATOM0_CH2_P21_4     //舵机接口


#endif /* CODE_PIN_DEFINE_H_ */
