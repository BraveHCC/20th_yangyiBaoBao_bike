#include "packet.h"

#if RAW_IMU_DUMP

#ifndef IMUSOL_PRINT_EVERY_N
#define IMUSOL_PRINT_EVERY_N 5
#endif

// --- 小端读取工具（仅本文件可见） ---
static inline uint32_t le_u32(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}
static inline float le_f32(const uint8_t *p) {
    float v;
    memcpy(&v, p, 4);   // 按小端重解释为 float（不进行任何缩放/压缩）
    return v;
}

// 仅打印：ts_ms、roll_deg、gyr_z_dps
static void hexdump(const char *tag, const uint8_t *data, int len)
{
    (void)tag; // 本实现不使用 tag，保留以兼容原接口

    // 1) 限频计数（通过后再解析，确保"每 N 帧一行"）
    static unsigned s_print_ct = 0;
    s_print_ct++;
    if ((s_print_ct % IMUSOL_PRINT_EVERY_N) != 0) {
        return; // 非打印周期：直接返回
    }

    // 2) 识别 payload：优先判断是否是完整帧（5A A5 LEN CRC + PAYLOAD）
    const uint8_t *payload = NULL;
    int            plen    = 0;

    if (len >= 6 && data[0] == 0x5A && data[1] == 0xA5) {
        // 帧头命中：读取 LEN，小端
        uint16_t L = (uint16_t)data[2] | ((uint16_t)data[3] << 8);
        // 仅当本次传入的 data 缓冲包含"完整的帧头+payload"才读取
        if (6 + (int)L <= len) {
            payload = &data[6];
            plen    = (int)L;
        } else {
            // 不是完整帧，静默返回（避免打印碎片导致数字紊乱）
            return;
        }
    } else if (len >= 76 && data[0] == 0x91) {
        // 直接就是 IMUSOL 的 payload
        payload = data;
        plen    = len;
    } else {
        // 既不是完整帧也不是 IMUSOL payload，静默返回
        return;
    }

    // 3) 仅当是 IMUSOL(0x91) 且长度满足 76 字节时，打印三项
    if (!(payload && plen >= 76 && payload[0] == 0x91)) {
        return;
    }

    // 字段偏移（按官方 IMUSOL 浮点布局）：
//     tag(0)=0x91, id(1), rev(2..3), prs(4..7,f32), ts(8..11,u32),
//     acc(12..23,f32x3), gyr(24..35,f32x3), mag(36..47,f32x3),
//     eul(48..59,f32x3: roll, pitch, yaw), quat(60..75,f32x4)
    const uint8_t *p = payload;

//    uint32_t ts_ms = le_u32(&p[8]);   // 时间戳 (ms)
//    float    roll  = le_f32(&p[48]);  // 欧拉角 Roll (deg)
//    float    gyr_z = le_f32(&p[32]);  // 角速度 Z 轴 (deg/s)
//
//    // 一行输出，固定三项；不进行单位/坐标/滤波上的任何"结算"
//    // （如需要更多小数位，可把 %.6f 改为更大精度）
//    printf("ts_ms=%lu, roll_deg=%.6f, gyr_z_dps=%.6f\r\n",
//           (unsigned long)ts_ms, roll, gyr_z);

    // 时间戳：偏移8字节
        uint32_t ts_ms = p[8] | (p[9] << 8) | (p[10] << 16) | (p[11] << 24);

        // 角速度Z：偏移32字节 (24 + 8 = 32，Z是第3个float)
        float gyr_z;
        memcpy(&gyr_z, &p[32], 4);

        // 欧拉角Roll：偏移48字节 (Roll是第1个float)
        float roll;
        memcpy(&roll, &p[48], 4);

        // 一行输出，固定三项
        printf("ts_ms=%lu, roll_deg=%.3f, gyr_z_dps=%.3f\r\n",
               (unsigned long)ts_ms, roll, gyr_z);

}

#endif


#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x)   (sizeof(x) / sizeof((x)[0]))
#endif

#ifndef CH_OK
#define CH_OK   (0)
#endif

#ifndef CH_ERR
#define CH_ERR  (1)
#endif
uint32_t frame_count;



/**
 * @file packet.c
 * @brief IMU数据包解析器 - 用于解析CH100系列IMU传感器的数据协议
 *
 * 协议格式：
 *  帧头(2B)   长度(2B)   CRC(2B)     有效载荷(N字节)
 *  [5A A5]   [LEN_L H]  [CRC_L H]   [PAYLOAD...]
 *
 * 支持的数据类型：
 *  - IMUSOL(0x91): 76字节传感器数据包，包含加速度、角速度、磁场、欧拉角、四元数等
 *
 * 主要功能：
 *  - 状态机式数据包解析
 *  - CRC16校验保证数据完整性
 *  - 支持原始数据调试输出
 *  - 回调机制处理解析完成的数据
 *
 * 使用流程：
 *  1. packet_decode_init() 初始化解析器和回调函数
 *  2. 将串口接收的字节逐个送入 packet_decode()
 *  3. 完整帧解析成功后通过回调函数通知应用层
 *
 * @note 编译时可定义 RAW_IMU_DUMP 来启用原始数据打印功能
 * @version 1.0
 * @date 2024
 */
static void crc16_update(uint16_t *currect_crc, const uint8_t *src, uint32_t len)
{
    uint32_t crc = *currect_crc;
    uint32_t j;
    for (j=0; j < len; ++j)
    {
        uint32_t i;
        uint32_t byte = src[j];
        crc ^= byte << 8;
        for (i = 0; i < 8; ++i)
        {
            uint32_t temp = crc << 1;
            if (crc & 0x8000)
            {
                temp ^= 0x1021;
            }
            crc = temp;
        }
    }
    *currect_crc = (uint16_t)crc;
}


//enum status     //一共是数据接收过程的7个状态
//{                       //等待的数据         状态说明
//    kStatus_Idle,       //帧头1 (0x5A)     空闲状态 - 等待帧开始
//    kStatus_Cmd,        //帧头2 (0xA5)     确认帧类型 - 检查是否是有效帧
//    kStatus_LenLow,     //长度低字节         读取数据长度 - 第一个长度字节
//    kStatus_LenHigh,    //长度高字节         完成长度读取 - 第二个长度字节
//    kStatus_CRCLow,     //CRC低字节         读取CRC校验 - 第一个CRC字节
//    kStatus_CRCHigh,    //CRC高字节         完成CRC读取 - 第二个CRC字节
//    kStatus_Data,       //有效载荷数据        接收数据内容 - 接收实际传感器数据
//};
/*  本包协议中一帧的组成： 5A  A5  LEN_L  LEN_H  CRC_L  CRC_H  PAYLOAD[LEN]
 *  LEN 为 小端两字节（LEN_L 低位在前，LEN_H 高位在后）
 *  payload_len 变量就是把上述两个字节合成的整数，表示后面 PAYLOAD 的长度
 *  PAYLOAD（有效载荷） 是一帧里真正承载"业务数据"的那一段字节——不包含帧头和 CRC（即：长度为 LEN 的数据区，真正的传感器数据就放在这里）
 *  当前的用法里，PAYLOAD 里通常是一个 IMUSOL(0x91) 数据块（76 字节，浮点数）：
 *  [0]  tag=0x91
 *  [1]  id
 *  [2:3]  rev(保留)                                 保留字段，以后给商家用的，我们不用管
 *  [4:7]  prs   (float)                            气压
 *  [8:11] ts_ms (uint32, ms)                       时间戳
 *  [12:23]  acc[3]  (float, g)                     三轴加速度，float[3]，单位为 g（1g 为重力加速度），顺序 X、Y、Z
 *  [24:35]  gyr[3]  (float, deg/s)                 三轴角速度（陀螺），float[3]，单位 deg/s（度/秒），顺序 X、Y、Z
 *  [36:47]  mag[3]  (float, uT)                    三轴磁场强度，float[3]，单位 uT（微特斯拉），顺序 X、Y、Z
 *  [48:59]  eul[3]  (float, deg: roll/pitch/yaw)   欧拉角
 *  [60:75]  quat[4] (float: w,x,y,z)               四元数
 *
 */
enum status
{
    kStatus_Idle,     // 空闲：等待 0x5A；    收到 0x5A → kStatus_Cmd；否则保持 Idle
    kStatus_Cmd,      // 等待 0xA5（TYPE）；  收到 → kStatus_LenLow；否则回 Idle 重新找帧头
    kStatus_LenLow,   // 读取 LEN 低字节（小端），保存 payload_len 低 8 位 → kStatus_LenHigh
    kStatus_LenHigh,  // 读取 LEN 高字节，组合 payload_len（建议做上限校验）→ kStatus_CRCLow
    kStatus_CRCLow,   // 读取 CRC16 低字节（Modbus/IBM, init=0xFFFF, poly=0xA001）→ kStatus_CRCHigh
    kStatus_CRCHigh,  // 读取 CRC16 高字节，得到接收 CRC；ofs=0 → kStatus_Data
    kStatus_Data,     // 连续收 PAYLOAD[LEN] 到 buf；收满后本地重算 CRC 与接收 CRC 比对，成功回调；最后回 Idle
};

/* function pointer */
static on_data_received_event event_handler;
static packet_t *RxPkt;

/**
* @brief  初始化状态解码模块
* @note   完成初始化一个引腿配置
* @param  pkt 接收指针区
* @param  接收成功回调函数
* @code
*      void OnDataReceived(Packet_t *pkt)
*      {
*          pkt->buf 为数据
*          pkt->payload_len 为接收到的字节长度
*      }
*
*      Packet_t pkt;
*      Packet_DecodeInit(&pkt, OnDataReceived);
* @endcode
* @retval None
*/
void packet_decode_init(packet_t *pkt, on_data_received_event func)
{
    event_handler = func;
    memset(pkt, 0, sizeof(packet_t));
    RxPkt = pkt;
}

uint32_t packet_decode(uint8_t c)
{
    static uint16_t CRCReceived   = 0;          // 接收到的 CRC（小端：L,H）
    static uint16_t CRCCalculated = 0;          // 本地计算 CRC
    static uint8_t  status        = kStatus_Idle;
    static uint8_t  crc_header[4] = {0x5A, 0xA5, 0x00, 0x00};

    switch (status)
    {
        case kStatus_Idle:                          // 空闲态：等待帧起始 0x5A
            if (c == 0x5A)                          // 收到 0x5A 认为可能是新帧
            {
                status = kStatus_Cmd;               // 跳到读取 TYPE
            }
            break;

        case kStatus_Cmd:                           // 读取 TYPE（协议固定为 0xA5）
            RxPkt->type = c;
            if (RxPkt->type == 0xA5)                // 仅接受 0xA5
            {
                status = kStatus_LenLow;            // 继续读取 LEN_L
            }
            else
            {
                status = kStatus_Idle;              // 类型不匹配，回到 Idle 重新找帧头
            }
            break;

        case kStatus_LenLow:                        // 读取 LEN 低字节
            RxPkt->payload_len = c;                 // 暂存 LEN_L
            crc_header[2]      = c;                 // 记录到 CRC 头部
            status             = kStatus_LenHigh;   // 继续读 LEN_H
            break;

        case kStatus_LenHigh:                       // 读取 LEN 高字节
            RxPkt->payload_len |= (uint16_t)(c << 8);
            crc_header[3]       = c;                // 记录到 CRC 头部
            status              = kStatus_CRCLow;   // 继续读 CRC_L
            break;

        case kStatus_CRCLow:                        // 读取 CRC 低字节
            CRCReceived = c;
            status      = kStatus_CRCHigh;          // 继续读 CRC_H
            break;

        case kStatus_CRCHigh:                       // 读取 CRC 高字节
            CRCReceived     |= (uint16_t)(c << 8);
            RxPkt->ofs        = 0;                  // 重置 payload 写入偏移
            CRCCalculated     = 0;                  // 重置本地 CRC
            status            = kStatus_Data;       // 进入数据接收阶段
            break;

        case kStatus_Data:                          // 接收 PAYLOAD[LEN]
            RxPkt->buf[RxPkt->ofs++] = c;

            // 越界保护
            if (RxPkt->ofs >= MAX_PACKET_LEN)
            {
                status = kStatus_Idle;
                return CH_ERR;
            }

            // 收满一帧 payload，并且 TYPE 确认是 0xA5
            if (RxPkt->ofs >= RxPkt->payload_len && RxPkt->type == 0xA5)
            {
                // 计算 CRC：5A A5 LEN_L LEN_H + PAYLOAD
                crc16_update(&CRCCalculated, crc_header, 4);
                crc16_update(&CRCCalculated, RxPkt->buf, RxPkt->ofs);

                if (CRCCalculated == CRCReceived)
                {
                    frame_count++;                  // 帧计数（原有逻辑保留）

                #if RAW_IMU_DUMP
                    // 组一份完整帧：PRE TYPE LEN_L LEN_H CRC_L CRC_H + PAYLOAD
                    uint8_t full[6 + MAX_PACKET_LEN];
                    int     frame_bytes = 0;

                    full[0] = 0x5A;
                    full[1] = 0xA5;
                    full[2] = crc_header[2];       // LEN_L
                    full[3] = crc_header[3];       // LEN_H
                    full[4] = (uint8_t)(CRCReceived & 0xFF);        // CRC_L
                    full[5] = (uint8_t)((CRCReceived >> 8) & 0xFF); // CRC_H
                    frame_bytes = 6;

                    memcpy(&full[6], RxPkt->buf, RxPkt->ofs);
                    frame_bytes += RxPkt->ofs;

                    hexdump("CH100 FRAME", full, frame_bytes);

                    status = kStatus_Idle;
                    return CH_OK;
                #else
                    // 正常模式：交给上层 on_data_received 回调去解析 payload
                    event_handler(RxPkt);
                #endif
                }

                // CRC 成功或失败，都回到 Idle，等待下一帧
                status = kStatus_Idle;
            }
            break;

        default:
            status = kStatus_Idle;
            break;
    }

    return CH_OK;
}
