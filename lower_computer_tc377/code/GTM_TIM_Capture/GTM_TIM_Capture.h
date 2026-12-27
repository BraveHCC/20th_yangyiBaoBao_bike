#ifndef GTM_TIM_CAPTURE_H_
#define GTM_TIM_CAPTURE_H_
//#include "zf_common_headfile.h"
//#include "IfxGtm_Tim_In.h"
extern int gtm_capture_1;
extern int gtm_capture_2;
extern int gtm_capture_3;
extern int gtm_capture_4;
extern int gtm_capture_5;
extern int gtm_capture_6;
extern int gtm_capture_7;
extern float g_measuredPwmFreq_Hz;

extern float Kalman_gtm1;
extern float Kalman_gtm2;
extern float Kalman_gtm3;
extern float Kalman_gtm4;
extern float Kalman_gtm5;
extern float Kalman_gtm6;
extern int flag_start;
extern float YK_speed;

//extern IfxGtm_Tim_In driver;
void init_TIM(void);
void generate_PWM(void);
void measure_PWM(void);
void pwm_input_init(void);
void GTM_Control(void);

#endif /* GTM_TIM_CAPTURE_H_ */
