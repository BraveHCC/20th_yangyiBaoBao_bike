#ifndef _TEST_H_
#define _TEST_H_

#include "zf_common_headfile.h"

#define SMOOTH_MAX_WINDOW  5   // 最大窗口长度，可自己改


extern int flag_test;
extern uint32 test_time;
extern int ch100_rx_flag;
extern uint32 duty_test;


float SmoothFilter(float input, int window_size);

#endif /* CODE_PIN_DEFINE_H_ */
