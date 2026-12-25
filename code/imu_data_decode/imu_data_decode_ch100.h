#ifndef __IMU_DATA_DECODE_CH100_H__
#define __IMU_DATA_DECODE_CH100_H__
//用于将一帧中的PAYLOAD部分翻译为加速度，加速度，欧拉角等数据

#include "zf_common_headfile.h"


#define MAX_LENGTH 16

#define CH100_UART        UART_3
#define CH100_UART_TX     UART3_TX_P00_0
#define CH100_UART_RX     UART3_RX_P00_1
#define CH100_UART_BAUD   115200

#define BIT_VALID_ID   (0x01)
#define BIT_VALID_ACC  (0x02)
#define BIT_VALID_GYR  (0x04)
#define BIT_VALID_MAG  (0x08)
#define BIT_VALID_EUL  (0x10)
#define BIT_VALID_QUAT (0x20)
#define BIT_VALID_TIME (0x40)
#define BIT_VALID_ALL  (BIT_VALID_ID | BIT_VALID_ACC | BIT_VALID_GYR | BIT_VALID_MAG | BIT_VALID_EUL | BIT_VALID_QUAT | BIT_VALID_TIME)


typedef struct{
  float Pitch;  //俯仰角
  float Yaw;    //偏航角
  float Roll;   //翻滚角
  float Gyro_pitch;
  float Gyro_yaw;
  float Gyro_roll;
}gyroscope;

typedef struct id0x91_t {
        uint8_t     tag;                /* 0x91 */
        uint8_t     id;
        uint8_t     rev[6];             /* reserved *///rev[6] 实际对应 rev[2]+prs(4B)，目前未使用
        uint32_t    ts;                 /* timestamp */
        float       acc[3];
        float       gyr[3];
        float       mag[3];
        float       eul[3];             /* eular angles:R/P/Y */
        float       quat[4];            /* quaternion */

}id0x91_t;

typedef enum
{
    kItemID =                   0x90,   /* user programed ID   */
    kItemAccRaw =               0xA0,   /* raw acc             */
    kItemGyrRaw =               0xB0,   /* raw gyro            */
    kItemMagRaw =               0xC0,   /* raw mag             */
    kItemRotationEul =          0xD0,   /* eular angle         */
    kItemRotationQuat =         0xD1,   /* att q               */
    kItemPressure =             0xF0,   /* pressure            */
    kItemEnd =                  0x00,
    KItemIMUSOL =               0x91,   /* IMUSOL  */
    KItemGWSOL =                0x62,   /* RFSOL  */
}ItemID_t;

typedef struct id0x62_t {
    uint8_t tag;
    uint8_t gw_id;
    uint8_t n;
    id0x91_t id0x91[MAX_LENGTH];
} id0x62_t;

extern id0x91_t id0x91;
extern id0x62_t id0x62;
extern uint8_t bitmap;
extern gyroscope CH100;
extern gyroscope angle_zero;//机械零点
extern gyroscope Average;
extern uint32_t frame_rate;                               //获取帧频率
extern  uint8_t usart1_output_flag;                        //向终端输出标志

extern float pitch_Gyr_ave[5];
extern float yaw_Gyr_ave[5];
extern float pitch_ave[5];
extern float yaw_ave[5];

//extern float speed_dll;

int imu_data_decode_init(void);
void CH100_uart_init(void);
void CH100_uart_callback(void);
//int get_imu_data(id0x91_t *data);
//int get_gw_data(id0x62_t *data);
//void CH100_read(void);

//float StringToFloat(char p[]);
int StringToInt(char p[]);
#endif


