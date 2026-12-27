#ifndef __Tof_Driver__
#define __Tof_Driver__

#include <stdint.h>

/*========================= STP-23L（195 字节，0xAA 帧头） =========================*/

#define TOF_STP23L_POINT_COUNT 12U
#define TOF_STP23L_FRAME_SIZE 195U

typedef struct
{
    int16_t distance;       // 距离，单位 mm
    uint16_t noise;         // 环境噪声
    uint32_t peak;          // 接收强度
    uint8_t confidence;     // 置信度
    uint32_t intg;          // 积分次数
    int16_t reftof;         // 温度表征值
} Tof_STP23L_Point_t;

typedef struct
{
    Tof_STP23L_Point_t point[TOF_STP23L_POINT_COUNT];
    uint32_t timestamp;
    uint8_t checksum;   //字节校验和
    uint32_t DWT_Count;
} Tof_STP23L_Frame_t;

uint8_t Tof_STP23L_Feed(const uint8_t *Data, uint16_t Size);
void Tof_STP23L_Reset(void);
void Tof_STP23L_Estimate_Reset(void);
float Tof_STP23L_Estimate(float *Tof_STP23L_Displacement_M, float *Tof_STP23L_Speed_M);

/*========================= STP-23（47 字节，0x54 帧头） =========================*/

#define TOF_STP23_POINT_COUNT 12U
#define TOF_STP23_FRAME_SIZE 47U

typedef struct
{
    uint16_t distance;       // 距离，单位 mm
    uint8_t intensity;       // 信号强度
} Tof_STP23_Point_t;

typedef struct
{
    uint8_t header;          // 起始符，固定 0x54
    uint8_t ver_len;         // 固定 0x2C（12 个测量点）
    uint16_t temperature;    // 温度 ADC 原始值，无量纲
    uint16_t start_angle;    // 起始角度，单位 0.01 度
    Tof_STP23_Point_t point[TOF_STP23_POINT_COUNT];
    uint16_t end_angle;      // 结束角度，单位 0.01 度
    uint16_t timestamp;      // 时间戳，单位 ms
    uint8_t crc8;            // 帧尾 CRC8（多项式 0x4D，初值 0）
    uint32_t DWT_Count;      // 解包成功时刻的 DWT 计数，供以后预测使用
} Tof_STP23_Frame_t;

uint8_t Tof_STP23_Feed(const uint8_t *Data, uint16_t Size);
void Tof_STP23_Reset(void);

#endif
