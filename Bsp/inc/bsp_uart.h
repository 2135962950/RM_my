#ifndef __UART_BSP_H
#define __UART_BSP_H

#include "main.h"
#include "usart.h"


#define rc_Init \
{     \
    0,\
    0,\
    0,\
    0,\
    0,\
    0,\
    0,\
}


/**
 * ============================================================
 *  SBUS / DBUS 协议说明
 * ============================================================
 * SBUS 是一种串行遥控器协议，由 Futaba 提出，大疆 RoboMaster 
 * 的 DBUS 接收器（如 DR16）也使用此协议。
 * 
 * 物理层：串口，波特率 100000，9 位数据位，偶校验，2 位停止位
 * 数据帧：每帧固定 25 字节
 *   - 字节 0：帧头，固定 0x0F
 *   - 字节 1~22：22 个字节存放 16 个通道数据，每个通道 11 位
 *   - 字节 23：通道 8 的高 2 位 + 连接状态标志
 *   - 字节 24：帧尾，固定 0x00
 * ============================================================
 */

/* SBUS 一帧数据的大小（25 字节） */
#define BUFF_SIZE	18

/* 原始接收缓冲区，存放从 UART 收到的 SBUS 原始数据 */
extern uint8_t rx_buff[BUFF_SIZE];

/** 
 * @brief 遥控器数据结构体
 * 
 * 存储从 DBUS 协议解析出来的所有遥控器数据，
 * 包括原始通道值、摇杆值、开关按键值等。
 */
typedef struct 
{
   int16_t ch0;   //摇杆
   int16_t ch1;
   int16_t ch2;
   int16_t ch3;
   int16_t roll;   //左上滚轮
   uint8_t sw1;    //拨杆1
   uint8_t sw2;    //拨杆2

}__attribute__((packed)) remoter_DR16_t;

extern remoter_DR16_t remoter_DR16;

void rc_to_remoter(remoter_DR16_t *rc , uint8_t *buff);
void HAL_UART5_RxEventCallback( uint16_t Size);
void HAL_UART5_ErrorCallback();


#endif /*__UART_BSP_H__ */
