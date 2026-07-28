#include "bsp_serial.h"


void vofa_init()
{
    Serial_Init();
}
void vofa_FireWater(float data_1, float data_2)
{
    uint8_t buf[9];                // 4*2 = 8 bytes
    memcpy(buf,      &data_1, 4);  // 第一个 float
    memcpy(buf + 4,  &data_2, 4);  // 第二个 float
    buf[8] = '\n';
    Serial_SendArray(buf, 8);      // 发送 8 字节
}

// JustFloat：小端 float 数组 + 尾帧 0x00 0x00 0x80 0x7F
void vofa_JustFloat(float data_1, float data_2)
{
    uint8_t buf[12];
    memcpy(buf,      &data_1, 4);
    memcpy(buf + 4,  &data_2, 4);
    buf[8]  = 0x00;
    buf[9]  = 0x00;
    buf[10] = 0x80;
    buf[11] = 0x7f;
    Serial_SendArray(buf, 12);
}
