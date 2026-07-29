#ifndef __REMOTE_H
#define __REMOTE_H

#include "main.h"

#define RC_FRAME_LENGTH 18   //DT7遥控器一次发送的数据量为18字节
#define SBUS_RX_BUF_NUM 36   //重置DMA接收数量为遥控器两倍长度36
#define RC_TIMEOUT_MS   50  //遥控器断连超时阈值 (ms)

extern volatile uint8_t SBUS_MultiRx_Buf[2][RC_FRAME_LENGTH];  //定义遥控器接收的双缓冲区

/**
 * @brief 遥控器数据结构体
 *
 * 存储从 DBUS 协议解析出来的所有遥控器数据，
 * 包括原始通道值、摇杆值、开关按键值等。
 */
typedef struct
{
   int16_t ch0;       //摇杆
   int16_t ch1;
   int16_t ch2;
   int16_t ch3;
   int16_t roll;      //左上滚轮
   uint8_t sw1;       //拨杆1
   uint8_t sw2;       //拨杆2
   uint8_t connected; //遥控器连接状态: 0 = 断连, 1 = 已连接

}__attribute__((packed)) remoter_DR16_t;

/*遥控器数据初始化*/
#define rc_Init \
{     \
    0,\
    0,\
    0,\
    0,\
    0,\
    0,\
    0,\
    0,\
}

/** 
 * @brief 遥控器接收心跳计数
 * 每次收到有效 DBUS 帧 +1，用于连接状态检测
 */
extern volatile uint32_t rc_heartbeat;

extern volatile remoter_DR16_t remoter_DR16;  //声明


void USART_DMAEx_MultiBuffer_Init(UART_HandleTypeDef *huart, volatile uint8_t *DstAddress, volatile uint8_t *SecondMemAddress, uint16_t DataLength);
void rc_to_remoter( volatile uint8_t *buff, volatile remoter_DR16_t *rc);
void HAL_TIM24_Callback_remote(void);
void HAL_UART5_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size);


#endif


