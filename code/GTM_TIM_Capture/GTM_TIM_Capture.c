#include "Ifx_Types.h"
#include "IfxGtm_Tim_In.h"
#include "IfxGtm_Tom_Pwm.h"
#include "zf_common_headfile.h"
/*********************************************************************************************************************/
#define GTM_PWM_IN_PRIORITY 80          //输入捕获中断优先级


#define PWM_OUT           IfxGtm_TOM0_5_TOUT40_P32_4_OUT
#define PWM_IN_1          IfxGtm_TIM2_1_P20_13_IN
#define PWM_IN_2          IfxGtm_TIM3_0_P20_12_IN
#define PWM_IN_3          IfxGtm_TIM3_7_P20_11_IN
#define PWM_IN_4          IfxGtm_TIM2_6_P20_10_IN
#define PWM_IN_5          IfxGtm_TIM3_5_P20_9_IN
#define PWM_IN_6          IfxGtm_TIM0_7_P20_8_IN
#define PWM_IN_7          IfxGtm_TIM1_5_P20_7_IN
#define PWM_PERIOD      50000                           /* PWM signal period for the TOM                            */
#define DUTY_CYCLE      PWM_PERIOD / 2                  /* PWM signal duty cycle for the TOM                        */

//float Kalman_gtm1 = 0;
//float Kalman_gtm2 = 0;
//float Kalman_gtm3 = 0;
//float Kalman_gtm4 = 0;
//float Kalman_gtm5 = 0;
//float Kalman_gtm6 = 0;

IfxGtm_Tim_In driver;
/*********************************************************************************************************************/
/*-------------------------------------------------Global variables--------------------------------------------------*/
/*********************************************************************************************************************/
int gtm_capture_1 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
float g_measuredPwmFreq_Hz = 0.0;                     /* Global variable for frequency calculation of PWM signal  */
float g_measuredPwmPeriod = 0.0;                      /* Global variable for period calculation of PWM signal     */
IfxGtm_Tim_In g_driverTIM_1;                              /* TIM driver structure                                     */
boolean g_dataCoherent_1 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_2 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_2;                              /* TIM driver structure                                     */
boolean g_dataCoherent_2 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_3 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_3;                              /* TIM driver structure                                     */
boolean g_dataCoherent_3 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_4 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_4;                              /* TIM driver structure                                     */
boolean g_dataCoherent_4 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_5 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_5;                              /* TIM driver structure                                     */
boolean g_dataCoherent_5 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_6 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_6;                              /* TIM driver structure                                     */
boolean g_dataCoherent_6 = FALSE;                         /* Boolean to know if the measured data is coherent         */

int gtm_capture_7 = 0;                   /* Global variable for duty cycle of generated PWM signal   */
IfxGtm_Tim_In g_driverTIM_7;                              /* TIM driver structure                                     */
boolean g_dataCoherent_7 = FALSE;                         /* Boolean to know if the measured data is coherent         */



/*********************************************************************************************************************/
/*---------------------------------------------Function Implementations----------------------------------------------*/
/*********************************************************************************************************************/

/* This function initializes the TIM to capture a PWM signals */
void init_TIM(void)
{
    IfxGtm_Tim_In_Config configTIM_1;
    IfxGtm_Tim_In_initConfig(&configTIM_1, &MODULE_GTM);                  /* Initialize default parameters            */
    configTIM_1.filter.inputPin = &PWM_IN_1;                                /* Select input port pin                    */
    configTIM_1.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
    IfxGtm_Tim_In_init(&g_driverTIM_1, &configTIM_1);                       /* Initialize the TIM                       */
//
    IfxGtm_Tim_In_Config configTIM_2;
    IfxGtm_Tim_In_initConfig(&configTIM_2, &MODULE_GTM);                  /* Initialize default parameters            */
    configTIM_2.filter.inputPin = &PWM_IN_2;                                /* Select input port pin                    */
    configTIM_2.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
    IfxGtm_Tim_In_init(&g_driverTIM_2, &configTIM_2);                       /* Initialize the TIM                       */
//
//    IfxGtm_Tim_In_Config configTIM_3;
//    IfxGtm_Tim_In_initConfig(&configTIM_3, &MODULE_GTM);                  /* Initialize default parameters            */
//    configTIM_3.filter.inputPin = &PWM_IN_3;                                /* Select input port pin                    */
//    configTIM_3.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
//    IfxGtm_Tim_In_init(&g_driverTIM_3, &configTIM_3);                       /* Initialize the TIM                       */
//
//    IfxGtm_Tim_In_Config configTIM_4;
//    IfxGtm_Tim_In_initConfig(&configTIM_4, &MODULE_GTM);                  /* Initialize default parameters            */
//    configTIM_4.filter.inputPin = &PWM_IN_4;                                /* Select input port pin                    */
//    configTIM_4.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
//    IfxGtm_Tim_In_init(&g_driverTIM_4, &configTIM_4);                       /* Initialize the TIM                       */
//
//    IfxGtm_Tim_In_Config configTIM_5;
//    IfxGtm_Tim_In_initConfig(&configTIM_5, &MODULE_GTM);                  /* Initialize default parameters            */
//    configTIM_5.filter.inputPin = &PWM_IN_5;                                /* Select input port pin                    */
//    configTIM_5.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
//    IfxGtm_Tim_In_init(&g_driverTIM_5, &configTIM_5);                       /* Initialize the TIM                       */
//
//    IfxGtm_Tim_In_Config configTIM_6;
//    IfxGtm_Tim_In_initConfig(&configTIM_6, &MODULE_GTM);                  /* Initialize default parameters            */
//    configTIM_6.filter.inputPin = &PWM_IN_6;                                /* Select input port pin                    */
//    configTIM_6.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
//    IfxGtm_Tim_In_init(&g_driverTIM_6, &configTIM_6);
//
//    IfxGtm_Tim_In_Config configTIM_7;
//    IfxGtm_Tim_In_initConfig(&configTIM_7, &MODULE_GTM);                  /* Initialize default parameters            */
//    configTIM_7.filter.inputPin = &PWM_IN_7;                                /* Select input port pin                    */
//    configTIM_7.filter.inputPinMode = IfxPort_InputMode_pullUp;         /* Select input port pin mode               */
//    IfxGtm_Tim_In_init(&g_driverTIM_7, &configTIM_7);
}

/* Initialization of the TOM and generation of a PWM signal */
//void generate_PWM(void)
//{
//    IfxGtm_Tom_Pwm_Config tomConfig;                                    /* Timer configuration structure            */
//    IfxGtm_Tom_Pwm_Driver tomDriver;                                    /* Timer driver structure                   */
//    IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_FXCLK);       /* Enable the FXU clocks                    */
//
//    IfxGtm_Tom_Pwm_initConfig(&tomConfig, &MODULE_GTM);                 /* Initialize default parameters            */
//
//    tomConfig.tom = PWM_OUT.tom;                                        /* Select the TOM                           */
//    tomConfig.tomChannel = PWM_OUT.channel;                             /* Select the channel                       */
//    tomConfig.period = PWM_PERIOD;                                      /* Set timer period                         */
//    tomConfig.dutyCycle = DUTY_CYCLE;                                   /* Set the duty cycle                       */
//    tomConfig.pin.outputPin = &PWM_OUT;                                 /* Set the pin as output                    */
//    tomConfig.synchronousUpdateEnabled = TRUE;                          /* Enable synchronous update                */
//    tomConfig.clock = IfxGtm_Tom_Ch_ClkSrc_cmuFxclk1;                   /* Select the FXU clock 1                   */
//
//    IfxGtm_Tom_Pwm_init(&tomDriver, &tomConfig);                        /* Initialize the module                    */
//    IfxGtm_Tom_Pwm_start(&tomDriver, TRUE);                             /* Start the generation of the PWM signal   */
//}

/* This function measures the period, the frequency and the duty cycle of the PWM signal */
void measure_PWM(void)
{
    // 更新GTM定时器1和2的测量数据（读取最新的PWM信号状态）
    IfxGtm_Tim_In_update(&g_driverTIM_1);                                         /* Update the measured data         */
    IfxGtm_Tim_In_update(&g_driverTIM_2);                                         /* Update the measured data         */
//    IfxGtm_Tim_In_update(&g_driverTIM_3);                                         /* Update the measured data         */
//    IfxGtm_Tim_In_update(&g_driverTIM_4);                                         /* Update the measured data         */
//    IfxGtm_Tim_In_update(&g_driverTIM_5);                                         /* Update the measured data         */
//    IfxGtm_Tim_In_update(&g_driverTIM_6);                                         /* Update the measured data         */
//    IfxGtm_Tim_In_update(&g_driverTIM_7);
////    g_measuredPwmPeriod = IfxGtm_Tim_In_getPeriodSecond(&g_driverTIM_1);          /* Get the period of the PWM signal */
////    g_measuredPwmFreq_Hz = 1 / g_measuredPwmPeriod;                             /* Calculate the frequency          */
    // 读取PWM1的占空比（百分比），乘以10后转为整数存储（放大精度，减少小数误差）
    gtm_capture_1 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_1, &g_dataCoherent_1)); /* Get the duty cycle     */
    // 读取PWM2的占空比，同样乘以10转为整数存储
    gtm_capture_2 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_2, &g_dataCoherent_2)); /* Get the duty cycle     */
//    gtm_capture_3 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_3, &g_dataCoherent_3)); /* Get the duty cycle     */
//    gtm_capture_4 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_4, &g_dataCoherent_4)); /* Get the duty cycle     */
//    gtm_capture_5 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_5, &g_dataCoherent_5)); /* Get the duty cycle     */
//    gtm_capture_6 = (int)(10*IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_6, &g_dataCoherent_6)); /* Get the duty cycle     */
//    gtm_capture_7 =(int)(100*(IfxGtm_Tim_In_getDutyPercent(&g_driverTIM_7, &g_dataCoherent_7)));

}

//输入捕获初始化
//void pwm_input_init(void)
//{
//    IfxGtm_enable(&MODULE_GTM);
//    if(!(MODULE_GTM.CMU.CLK_EN.U & 0x2))
//    {
//        IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0, 100000000);
//        IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_CLK0);
//    }
//
//    IfxGtm_Tim_In_Config config;
//    IfxGtm_Tim_In_initConfig(&config, &MODULE_GTM);
//    config.timIndex                     = IfxGtm_Tim_2;
//    config.channelIndex                 = IfxGtm_Tim_Ch_0;
//    config.isrPriority                  = GTM_PWM_IN_PRIORITY;
//    config.capture.irqOnNewVal          = TRUE;
//    config.capture.irqOnCntOverflow     = TRUE;
//    config.timeout.clock                = IfxGtm_Cmu_Clk_0;
//    config.filter.inputPin              = &IfxGtm_TIM2_0_P00_0_IN;
//    config.filter.inputPinMode          = IfxPort_InputMode_pullDown;
//
//    IfxGtm_Tim_In_init(&driver, &config);
//    driver.periodTick = FPWM;
//}
int flag_YKstart = 0;
float YK_speed;
void GTM_Control(void)
{
    measure_PWM();  // 先更新最新的PWM占空比测量值
// 对gtm_capture_1进行低通滤波（平滑PWM1的测量值，减少噪声）
    static float oldOutData1 = 0;                            //低通滤波
    float nowData1,nowOutData1=0,a1;
    a1=0.7;
    nowData1 = (float)gtm_capture_1;
    nowOutData1 = a1 * nowData1  + (1.0 - a1) * oldOutData1;
    oldOutData1 = nowOutData1;
    gtm_capture_1 = nowOutData1;
// 对gtm_capture_2进行低通滤波（平滑PWM2的测量值，减少噪声）
    static float oldOutData2 = 0;                            //低通滤波
    float nowData2,nowOutData2=0,a2;
    a2=0.7;
    nowData2 = (float)gtm_capture_2;
    nowOutData2 = a2 * nowData2  + (1.0 - a2) * oldOutData2;
    oldOutData2 = nowOutData2;
    gtm_capture_2 = nowOutData2;

// 若gtm_capture_1为0（可能PWM信号丢失），伺服角度设为0
    if(!gtm_capture_1){
        Servo_angle = 0;
    }else{
// 将PWM占空比转换为角度：(测量值 - 100)/3.6
// 注：100是基准值（对应0角度），3.6是比例系数（需根据硬件校准）
        Servo_angle = ((float)gtm_capture_1 - 100)/3.6;
    }


    if(gtm_capture_1 > 95&&gtm_capture_1 <105)
      {
          gtm_capture_1 = 100;
          flag_YKstart = 1;
      }
    if(gtm_capture_2 > 95&&gtm_capture_2 <105)
      {
          gtm_capture_2 = 100;
      }
//    if( gtm_capture_1 > 120 && flag_YKstart ==1)
//    {
//            Servo_angle+=0.2;
//            flag_YKstart = 0;
//    }
//
//    else if(gtm_capture_1 < 80 && flag_YKstart ==1)
//    {
//        Servo_angle-=0.2;
//        flag_YKstart = 0;
//    }

    Servo_angle = (Servo_angle > 10) ? 10 : (Servo_angle < -10) ? -10 : Servo_angle;

    if(gtm_capture_2 > 110)
    {
        YK_speed = 4;
    }
    else{
        YK_speed = 0;
    }
}
