#include "imu_data_decode_ch100.h"

volatile uint32_t g_frame_count = 0;   // 新增：全局帧计数（避免重复处理同一帧） hcc

static packet_t RxPkt; /* used for data receive */

gyroscope CH100;
gyroscope Average;

//均值滤波后的角速度
float roll_Gyr_ave[5];
float yaw_Gyr_ave[5];
float pitch_Gyr_ave[5];

//均值滤波后的角度
float roll_ave[5];
float yaw_ave[5];
float pitch_ave[5];

uint8_t bitmap;
uint32_t frame_rate;                               //获取帧频率
uint8_t usart1_output_flag;                        //向终端输出标志


__align(4)  id0x91_t id0x91; /* HI226 HI229 CH100 CH110 HI221 protocol packet*/
__align(4)  id0x62_t id0x62; /* HI221 Dongle protocol packet*/
//-------------------------------------------------------------------------------------------------------------------
//  @brief      CH100串口模块初始化
//  @param      NULL
//  @return     void
//  @since
//  Sample usage:CH100_uart_init();
//  @note
//-------------------------------------------------------------------------------------------------------------------
void CH100_uart_init(void)
{
    uart_init (CH100_UART, CH100_UART_BAUD, CH100_UART_TX, CH100_UART_RX);  //初始化串口
    uart_rx_interrupt(CH100_UART, 1);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      CH100串口模块 串口中断回调函数
//  @param      void
//  @return     void
//  @since
//  Sample usage:CH100_uart_callback();
//  @note       该函数在ISR文件 串口3中断程序被调用
//  X  ： Pitch
//  Y  :  Roll
//  Z  ： Yaw
//-------------------------------------------------------------------------------------------------------------------
//void CH100_uart_callback(void)    //滑动窗口
//{
//    char uart_date;
//
//    // 欧拉角平滑用计数器（0..3）
//    static int ct_p = 0;
//    // 角速度平滑用计数器（0..3）
//    static int ct_g = 0;
//
//    /* 4 点环形平均 */
//    enum { N = 4 };
//
//    // 角速度三轴运行和
//    static float sum_roll_g  = 0.0f;
//    static float sum_pitch_g = 0.0f;
//    static float sum_yaw_g   = 0.0f;
//    static int   cnt_g       = 0;
//
//    // 角度三轴运行和
//    static float sum_roll_p  = 0.0f;
//    static float sum_pitch_p = 0.0f;
//    static float sum_yaw_p   = 0.0f;
//    static int   cnt_p       = 0;
//
//    // "上一帧号"，防止同一帧被处理多次
//    static uint32_t last_frame = 0;
//
//    if (uart_query_byte(CH100_UART, (uint8*)&uart_date))
//    {
//        // 逐字节喂入协议解码状态机；解析成功时 on_data_received 会更新 id0x91 / bitmap / g_frame_count
//        packet_decode((uint8_t)uart_date);
//
//    #if RAW_IMU_DUMP
//        // 原始调试模式：只 dump 帧，不做后处理
//        return;
//    #endif
//
//        /* 只在检测到"新的一帧"时处理一次 */
//        uint32_t cur = g_frame_count;
//        if (cur == last_frame)
//        {
//            return;                 // 同一帧的多次中断触发，直接返回
//        }
//        last_frame = cur;
//
//        /* ==================== 角速度（三轴） ==================== */
//        if (bitmap & BIT_VALID_GYR)
//        {
//            //原来数据手册中：   X 轴 → Pitch，Y 轴 → Roll，Z 轴 → Yaw
//            //这里进行了重映射： X 轴 → Roll，Y 轴 → Pitch，Z 轴 → Yaw
//            CH100.Gyro_roll  = id0x91.gyr[0];    // X → Roll
//            CH100.Gyro_pitch = id0x91.gyr[1];    // Y → Pitch
//            CH100.Gyro_yaw   = id0x91.gyr[2];    // Z → Yaw
//            if (cnt_g < N)
//            {
//                // 填充期：累加和 + 写入环形缓冲
//                sum_roll_g  += CH100.Gyro_roll;
//                sum_pitch_g += CH100.Gyro_pitch;
//                sum_yaw_g   += CH100.Gyro_yaw;
//
//                roll_Gyr_ave[ct_g]   = CH100.Gyro_roll;
//                pitch_Gyr_ave[ct_g]  = CH100.Gyro_pitch;
//                yaw_Gyr_ave[ct_g]    = CH100.Gyro_yaw;
//
//                ct_g = (ct_g + 1) % N;
//                cnt_g++;
//            }
//            else
//            {
//                // 正常期：先减掉即将被覆盖的旧值，再写入新值并加入和
//                sum_roll_g  -= roll_Gyr_ave[ct_g];
//                sum_pitch_g -= pitch_Gyr_ave[ct_g];
//                sum_yaw_g   -= yaw_Gyr_ave[ct_g];
//
//                roll_Gyr_ave[ct_g]   = CH100.Gyro_roll;
//                pitch_Gyr_ave[ct_g]  = CH100.Gyro_pitch;
//                yaw_Gyr_ave[ct_g]    = CH100.Gyro_yaw;
//
//                sum_roll_g  += roll_Gyr_ave[ct_g];
//                sum_pitch_g += pitch_Gyr_ave[ct_g];
//                sum_yaw_g   += yaw_Gyr_ave[ct_g];
//
//                ct_g = (ct_g + 1) % N;
//            }
//
//            int denom_g = (cnt_g < N) ? cnt_g : N;
//            Average.Gyro_roll  = sum_roll_g  / denom_g;
//            Average.Gyro_pitch = sum_pitch_g / denom_g;
//            Average.Gyro_yaw   = sum_yaw_g   / denom_g;
//        }
//
//        /* ==================== 欧拉角（三轴） ==================== */
//        if (bitmap & BIT_VALID_EUL)
//        {
//            /*
//             * 不知道为什么，按照逻辑应该这么些，但是实测CH100.Roll和CH100.Pitch确是对调的
//            CH100.Roll    = id0x91.eul[0];     // 对应 X 轴旋转
//            CH100.Pitch   = id0x91.eul[1];     // 对应 Y 轴旋转
//            CH100.Yaw     = id0x91.eul[2];     // 对应 Z 轴旋转
//             *所以改为了下边的写法
//            */
//            CH100.Pitch    = id0x91.eul[0];     // 对应 X 轴旋转
//            CH100.Roll     = id0x91.eul[1];     // 对应 Y 轴旋转
//            CH100.Yaw      = id0x91.eul[2];     // 对应 Z 轴旋转
//
//            if (cnt_p < N)
//            {
//                sum_roll_p  += CH100.Roll;
//                sum_pitch_p += CH100.Pitch;
//                sum_yaw_p   += CH100.Yaw;
//
//                roll_ave[ct_p]   = CH100.Roll;
//                pitch_ave[ct_p]  = CH100.Pitch;
//                yaw_ave[ct_p]    = CH100.Yaw;
//
//                ct_p = (ct_p + 1) % N;
//                cnt_p++;
//            }
//            else
//            {
//                sum_roll_p  -= roll_ave[ct_p];
//                sum_pitch_p -= pitch_ave[ct_p];
//                sum_yaw_p   -= yaw_ave[ct_p];
//
//                roll_ave[ct_p]   = CH100.Roll;
//                pitch_ave[ct_p]  = CH100.Pitch;
//                yaw_ave[ct_p]    = CH100.Yaw;
//
//                sum_roll_p  += roll_ave[ct_p];
//                sum_pitch_p += pitch_ave[ct_p];
//                sum_yaw_p   += yaw_ave[ct_p];
//
//                ct_p = (ct_p + 1) % N;
//            }
//
//            int denom_p = (cnt_p < N) ? cnt_p : N;
//            Average.Roll  = sum_roll_p  / denom_p;
//            Average.Pitch = sum_pitch_p / denom_p;
//            Average.Yaw   = sum_yaw_p   / denom_p;
//        }
//    }
//}
//void CH100_uart_callback(void)      //原始
//{
//    char uart_date;
//
//    // "上一帧号"，防止同一帧被处理多次
//    static uint32_t last_frame = 0;
//
//    if (uart_query_byte(CH100_UART, (uint8*)&uart_date))
//    {
//        // 逐字节喂入协议解码状态机；解析成功时 on_data_received 会更新 id0x91 / bitmap / g_frame_count
//        packet_decode((uint8_t)uart_date);
//
//    #if RAW_IMU_DUMP
//        // 原始调试模式：只 dump 帧，不做后处理
//        return;
//    #endif
//
//        /* 只在检测到"新的一帧"时处理一次 */
//        uint32_t cur = g_frame_count;
//        if (cur == last_frame)
//        {
//            return;                 // 同一帧的多次中断触发，直接返回
//        }
//        last_frame = cur;
//
//        /* ==================== 角速度（三轴） ==================== */
//        if (bitmap & BIT_VALID_GYR)
//        {
//            // 原来数据手册中：   X 轴 → Pitch，Y 轴 → Roll，Z 轴 → Yaw
//            // 这里进行了重映射： X 轴 → Roll，Y 轴 → Pitch，Z 轴 → Yaw
//            CH100.Gyro_roll  = id0x91.gyr[0];    // X → Roll
//            CH100.Gyro_pitch = id0x91.gyr[1];    // Y → Pitch
//            CH100.Gyro_yaw   = id0x91.gyr[2];    // Z → Yaw
//
//            // 不滤波，Average 直接等于当前值
//            Average.Gyro_roll  = CH100.Gyro_roll;
//            Average.Gyro_pitch = CH100.Gyro_pitch;
//            Average.Gyro_yaw   = CH100.Gyro_yaw;
//        }
//
//        /* ==================== 欧拉角（三轴） ==================== */
//        if (bitmap & BIT_VALID_EUL)
//        {
//            /*
//             * 按你实测的映射：
//             *  CH100.Pitch = eul[0] （X 轴旋转）
//             *  CH100.Roll  = eul[1] （Y 轴旋转）
//             *  CH100.Yaw   = eul[2] （Z 轴旋转）
//             */
//            CH100.Pitch = id0x91.eul[0];
//            CH100.Roll  = id0x91.eul[1];
//            CH100.Yaw   = id0x91.eul[2];
//
//            // 不滤波，Average 直接等于当前值
//            Average.Roll  = CH100.Roll;
//            Average.Pitch = CH100.Pitch;
//            Average.Yaw   = CH100.Yaw;
//        }
//    }
//}

void CH100_uart_callback(void)  //四组平均
{
    char uart_date;

    // 欧拉角平滑用计数器（0..3）
    static int ct_p = 0;
    // 角速度平滑用计数器（0..3）
    static int ct_g = 0;

    /* 4 点环形平均 */
    enum { N = 4 };

    // 当前已经填充的有效点数量（刚开始不足 N 时用它做除数）
    static int filled_g = 0;
    static int filled_p = 0;

    // "上一帧号"，防止同一帧被处理多次
    static uint32_t last_frame = 0;

    if (uart_query_byte(CH100_UART, (uint8*)&uart_date))
    {
        // 逐字节喂入协议解码状态机；解析成功时 on_data_received 会更新 id0x91 / bitmap / g_frame_count
        packet_decode((uint8_t)uart_date);

    #if RAW_IMU_DUMP
        // 原始调试模式：只 dump 帧，不做后处理
        return;
    #endif

        /* 只在检测到"新的一帧"时处理一次 */
        uint32_t cur = g_frame_count;
        if (cur == last_frame)
        {
            return;                 // 同一帧的多次中断触发，直接返回
        }
        last_frame = cur;

        /* ==================== 角速度（三轴） ==================== */
        if (bitmap & BIT_VALID_GYR)
        {
            // 原来数据手册中：   X 轴 → Pitch，Y 轴 → Roll，Z 轴 → Yaw
            // 这里进行了重映射： X 轴 → Roll，Y 轴 → Pitch，Z 轴 → Yaw
            CH100.Gyro_roll  = id0x91.gyr[0];    // X → Roll
            CH100.Gyro_pitch = id0x91.gyr[1];    // Y → Pitch
            CH100.Gyro_yaw   = id0x91.gyr[2];    // Z → Yaw

            // 写入环形缓冲
            roll_Gyr_ave[ct_g]   = CH100.Gyro_roll;
            pitch_Gyr_ave[ct_g]  = CH100.Gyro_pitch;
            yaw_Gyr_ave[ct_g]    = CH100.Gyro_yaw;

            // 更新有效样本数，最大不超过 N
            if (filled_g < N)
            {
                filled_g++;
            }

            // 更新索引（0..N-1）
            ct_g++;
            if (ct_g >= N)
            {
                ct_g = 0;
            }

            // ===== 平均值滤波：每次都对当前样本重新求和再除 =====
            {
                float sum_roll  = 0.0f;
                float sum_pitch = 0.0f;
                float sum_yaw   = 0.0f;

                for (int i = 0; i < filled_g; i++)
                {
                    sum_roll  += roll_Gyr_ave[i];
                    sum_pitch += pitch_Gyr_ave[i];
                    sum_yaw   += yaw_Gyr_ave[i];
                }

                Average.Gyro_roll  = sum_roll  / filled_g;
                Average.Gyro_pitch = sum_pitch / filled_g;
                Average.Gyro_yaw   = sum_yaw   / filled_g;
            }
        }

        /* ==================== 欧拉角（三轴） ==================== */
        if (bitmap & BIT_VALID_EUL)
        {
            /*
             * 按你实测的映射：
             *  CH100.Pitch = eul[0] （X 轴旋转）
             *  CH100.Roll  = eul[1] （Y 轴旋转）
             *  CH100.Yaw   = eul[2] （Z 轴旋转）
             */
            CH100.Pitch = id0x91.eul[0];
            CH100.Roll  = id0x91.eul[1];
            CH100.Yaw   = id0x91.eul[2];

            // 写入环形缓冲
            roll_ave[ct_p]   = CH100.Roll;
            pitch_ave[ct_p]  = CH100.Pitch;
            yaw_ave[ct_p]    = CH100.Yaw;

            if (filled_p < N)
            {
                filled_p++;
            }

            ct_p++;
            if (ct_p >= N)
            {
                ct_p = 0;
            }

            // ===== 平均值滤波：每次都对当前样本重新求和再除 =====
            {
                float sum_roll  = 0.0f;
                float sum_pitch = 0.0f;
                float sum_yaw   = 0.0f;

                for (int i = 0; i < filled_p; i++)
                {
                    sum_roll  += roll_ave[i];
                    sum_pitch += pitch_ave[i];
                    sum_yaw   += yaw_ave[i];
                }

                Average.Roll  = sum_roll  / filled_p;
                Average.Pitch = sum_pitch / filled_p;
                Average.Yaw   = sum_yaw   / filled_p;
            }
        }
    }
}





static int stream2int16(int *dest,uint8_t *src)
{
    dest[0] = (int16_t)(src[0] | src[1] << 8);
    dest[1] = (int16_t)(src[2] | src[3] << 8);
    dest[2] = (int16_t)(src[4] | src[5] << 8);
    return 0;
}

/*  callback function of  when recv a data frame successfully */
//解析 RxPkt->buf 中的 payload 数据
//temp[3]中的顺序分别是X,Y,Z三个轴对应的数据   注意一定要看ch100的手册
//  X  ： Pitch
//  Y  :  Roll
//  Z  ： Yaw
//这个函数只是进行了数据的读取（按照手册上的数据顺序）
static void on_data_received(packet_t *pkt)
{
    int temp[3] = {0};          // 暂存3个int16（由stream2int16写入）
    int i = 0;
    int offset = 0;             // 在payload中的游标    /*是一个"指针/光标"的字节下标，用来指示当前解析到 payload（有效载荷）里的第几个字节*/
    uint8_t *p = pkt->buf;      // 指向payload起始

    if(pkt->type != 0xA5)       // 类型检查：本协议帧TYPE应为0xA5
    {
        return;                 // 不是A5则直接丢弃
    }

    /* 边界检查宏：确保本项所需字节足够，避免越界 */
    #define CHECK_LEN(NEED) do{ if(offset + (NEED) > pkt->payload_len) goto done; }while(0)

/*  关于TAG的解析
 *  实际中TAG就是一个标签，在每段数据前都有，后续根据标签来判断这段数据是什么（id，角速度等等），并进行相应的数据处理
 */
    bitmap = 0;                 // 清空有效标志位（哪些字段已解析）
    while(offset < pkt->payload_len)        // 从payload头部开始逐项解析，直到用完
    {

        switch(p[offset])                   // p[offset] 是"数据项tag"，决定后续字段格式/长度
        {
            case kItemID:                   // [TAG(1)+ID(1)]，共2字节
                CHECK_LEN(2);      // 安全检查
                bitmap |= BIT_VALID_ID;     //  将"ID 已解析"的那个标志位置 1
                id0x91.id = p[offset + 1];                          // 鉁� 修正：用offset
                offset += 2;                // 消耗本项：跳过TAG+ID
                break;

            case kItemAccRaw:               // 原始加速度：TAG(1)+3*int16(6)=7字节，单位缩放：/1000 -> g
                CHECK_LEN(7);
                bitmap |= BIT_VALID_ACC;
                stream2int16(temp, p + offset + 1);     // 从数据区读3个int16（小端）
                id0x91.acc[0] = (float)temp[0] / 1000;
                id0x91.acc[1] = (float)temp[1] / 1000;
                id0x91.acc[2] = (float)temp[2] / 1000;
                offset += 7;                            // 前进到下一项
                break;

            case kItemGyrRaw:               // 原始角速度：TAG+3*int16，单位缩放：/10 -> deg/s
                CHECK_LEN(7);
                bitmap |= BIT_VALID_GYR;
                stream2int16(temp, p + offset + 1);
                id0x91.gyr[0] = (float)temp[0] / 10;
                id0x91.gyr[1] = (float)temp[1] / 10;
                id0x91.gyr[2] = (float)temp[2] / 10;
                offset += 7;
                break;

            case kItemMagRaw:               // 原始磁场：TAG+3*int16，单位缩放：/10 -> uT
                CHECK_LEN(7);
                bitmap |= BIT_VALID_MAG;
                stream2int16(temp, p + offset + 1);
                id0x91.mag[0] = (float)temp[0] / 10;
                id0x91.mag[1] = (float)temp[1] / 10;
                id0x91.mag[2] = (float)temp[2] / 10;
                offset += 7;
                break;

            case kItemRotationEul:          // 原始欧拉角：TAG+3*int16
                CHECK_LEN(7);
                bitmap |= BIT_VALID_EUL;
                stream2int16(temp, p + offset + 1);
                id0x91.eul[0] = (float)temp[0] / 100;
                id0x91.eul[1] = (float)temp[1] / 100;
                id0x91.eul[2] = (float)temp[2] / 100;
                offset += 7;
                break;

            case kItemRotationQuat:         // 四元数：TAG(1)+4*float(16)=17字节
                CHECK_LEN(17);
                bitmap |= BIT_VALID_QUAT;
                memcpy((void *)id0x91.quat, p + offset + 1, sizeof( id0x91.quat));
                offset += 17;
                break;

            case kItemPressure:             // 气压：TAG(1)+float(4)=5字节（这里选择忽略其值）
                CHECK_LEN(5);
                // 如需要气压：float prs; memcpy(&prs, p+offset+1, 4);
                offset += 5;
                break;

//            case KItemIMUSOL:               // IMUSOL 浮点块（完整姿态集合），约76字节
//                CHECK_LEN(8);
//                bitmap = BIT_VALID_ALL;     // 直接认为所有字段有效
//                memcpy(&id0x91, p + offset, sizeof(id0x91_t)); // 鉁� 修正：从 p+offset
//                offset += sizeof(id0x91_t);
//                break;
            case KItemIMUSOL:
                CHECK_LEN(sizeof(id0x91_t));   // ★ 必须改成 struct 的真实长度
                bitmap = BIT_VALID_ALL;
                memcpy(&id0x91, p + offset, sizeof(id0x91_t));
                offset += sizeof(id0x91_t);
                break;

            case KItemGWSOL:                // 网关聚合：TAG(1)+n(1)+...+n个IMUSOL
                if (offset + 8 > pkt->payload_len) goto done;
                memcpy(&id0x62, p + offset, 8);                // 鉁� 修正：从 p+offset
                offset += 8;
                for (i = 0; i < id0x62.n; i++)
                {
                    CHECK_LEN(sizeof(id0x91_t));
                    bitmap = BIT_VALID_ALL;
                    memcpy((void *)&id0x62.id0x91, p + offset, sizeof(id0x91_t));
                    offset += sizeof(id0x91_t);
                }
                break;

            default:                        // 未知tag：跳过1字节，继续找下一项，防卡死
                offset++;
        }
    }
done:   // 可在此处根据bitmap做后续动作/统计
    g_frame_count++;     // 鉁� 标记"本帧已处理完成"，供回调外逻辑只处理一次

    #undef CHECK_LEN

}
int imu_data_decode_init(void)
{
    packet_decode_init(&RxPkt, on_data_received);
    return 0;
}

////-------------------------------------------------------------------------------------------------------------------
////  @brief     将字符串转化为数据(包含小数)
////  @param
////  @return
////  @since      v1.0
////  Sample usage:StringToFloat(FOC_rx_buffer);
////  @note
////-------------------------------------------------------------------------------------------------------------------
//float StringToFloat(char p[])
//{
//    uint16 i=0,j=0,t=0;
//    float temp=0;
//    float minus = 1;
//    for( ;i<19;i++)
//    {
//        if(((p[i]-'0')>=0&&(p[i]-'0')<=9)||p[i]=='.')//是数字或者小数点
//        {
//            if(p[i]=='.') //判断小数点存在的位置
//            {
//                t=1;  //小数点存在标志
//                j=i;  //记下小数点存在的位置
//            }
//            else
//            {
//                if(t) //如果在小数点后面
//                    temp=(double)(p[i]-'0')/pow(10,(i-j))+temp; //改为小数
//                else //在小数点前面
//                    temp=(double)(p[i]-'0')+temp*10;
//            }
//        }
//        if(p[i]=='-')
//            minus=-1;
//    }
//    return minus*temp;
//}

//-------------------------------------------------------------------------------------------------------------------
//  @brief      FOC串口模块 将字符串转化为数据(包含小数)
//  @param
//  @return
//  @since      v1.0
//  Sample usage:StringToFloat(FOC_rx_buffer);
//  @note
//-------------------------------------------------------------------------------------------------------------------
int StringToInt(char p[])
{
    uint16 i=0;
    int temp=0;
    for( ;i<19;i++)
    {
        if(((p[i]-'0')>=0&&(p[i]-'0')<=9))//是数字
        {
            temp=(p[i]-'0')+temp*10;
        }
    }
    return temp;
}
