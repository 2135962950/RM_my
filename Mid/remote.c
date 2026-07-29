#include "usart.h"
#include "dma.h"
#include "main.h"
#include "remote.h"
#include <stm32h7xx_hal_dma.h>
#include <string.h>
#include <stdlib.h>



volatile remoter_DR16_t remoter_DR16 = rc_Init;//遥控器数据解析值

volatile uint32_t rc_heartbeat = 0;  //遥控器接收心跳计数

volatile uint8_t SBUS_MultiRx_Buf[2][RC_FRAME_LENGTH];  //定义遥控器接收的双缓冲区

/**brief: DMA双缓冲区初始化
 *
 * @parm:
 * UART_HandleTypeDef *huart:   接收哪个串口数据的结构体指针
 * uint32_t *DstAddress:        第一个缓冲区的地址
 * uint32_t *SecondMemAddress:  第二个缓冲区的地址
 * uint32_t DataLength:         接收数据的长度
 */
void USART_DMAEx_MultiBuffer_Init(UART_HandleTypeDef *huart, volatile uint8_t *DstAddress, volatile uint8_t *SecondMemAddress, uint16_t DataLength)
{
 huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;  //设置 UART 的接收类型为 __"接收直到空闲__

 huart->RxEventType = HAL_UART_RXEVENT_IDLE;     //设置 UART 的接收事件类型为 __"空闲事件__

 huart->RxXferSize    = DataLength;      //设置本次 UART 接收的 __传输缓冲区大小__

 SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);  //使能串口DMA模式

 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);  //使能串口的空闲中断

do{__HAL_DMA_DISABLE(huart->hdmarx);
  }while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);  //在设置DMA接收起点和终点时关闭DMA数据传输

//配置好DMA传输起点、终点后，要使能DMA传输，将EN位置1
((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;  //将这M0AR寄存器和M1AR寄存器配置成代码中的变量地址即可。

((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;

((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;  //设置DMA数据传输量  DMA使用循环模式时，NDTR会自动重载成先前的值

SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

__HAL_DMA_ENABLE(huart->hdmarx);	  //使能DMA
}

/* ======================== 遥控器数据解析 ======================== */
/**
 * @brief:
 * 把从遥控器接收的原始数据转化为可用数据
 *
 * @param rc    解析后遥控器数据指针
 * @param buff  遥控器原始数据指针
 */
void rc_to_remoter( volatile uint8_t *buff, volatile remoter_DR16_t *rc)
{//用于处理接收到的遥控器（rc）数据，将接收到的字节解码
  rc->ch0 = (buff[0] | buff[1] << 8) & 0x07FF;  //将buff[0]和buff[1]的值组合为ch0通道的值，并将其限制在11位（通过与0x07FF按位与）
  rc->ch0 -= 1024;                              //由于数据在364到1684，将解码后的数据减去1024，使其中心值为0
  rc->ch1 = (buff[1] >> 3 | buff[2] << 5) & 0x07FF;
  rc->ch1 -= 1024;
  rc->ch2 = (buff[2] >> 6 | buff[3] << 2 | buff[4] << 10) & 0x07FF;
  rc->ch2 -= 1024;
  rc->ch3 = (buff[4] >> 1 | buff[5] << 7) & 0x07FF;
  rc->ch3 -= 1024;
  rc->roll = (buff[16] | (buff[17] << 8)) & 0x07FF;  //左上角滚轮
  rc->roll -= 1024;

  rc->sw1 = ((buff[5] >> 4) & 0x000C) >> 2;
  rc->sw2 = (buff[5] >> 4) & 0x0003;//sw1和sw2的值分别由相应的位计算得出

  if ((abs(rc->ch0) > 660) || \
      (abs(rc->ch1) > 660) || \
      (abs(rc->ch2) > 660) || \
      (abs(rc->ch3) > 660))

  {
    rc->ch0 = 0;
    rc->ch1 = 0;
    rc->ch2 = 0;
    rc->ch3 = 0;
    rc->roll = 0;
    rc->sw1 = 0;
    rc->sw2 = 0;
    rc->connected = 0;

  }
}




//串口5空闲中断
void HAL_UART5_RxEventCallback(UART_HandleTypeDef *huart,uint16_t Size)
{

 if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET)
 {
	  __HAL_DMA_DISABLE(huart->hdmarx);

	  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;

	  __HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

	  if(Size == RC_FRAME_LENGTH)
	  {
		  rc_to_remoter(SBUS_MultiRx_Buf[0],&remoter_DR16);
		  rc_heartbeat++;
		  remoter_DR16.connected = 1;  //收到帧,立即标记在线
	  }

 }else{
	 __HAL_DMA_DISABLE(huart->hdmarx);

	  ((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);

	  __HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);

	  if(Size == RC_FRAME_LENGTH)
	  {
		  rc_to_remoter(SBUS_MultiRx_Buf[1],&remoter_DR16);
		  rc_heartbeat++;
		  remoter_DR16.connected = 1;  //收到帧,立即标记在线
	  }
 }
		 __HAL_DMA_ENABLE(huart->hdmarx);
}

/**
 * @brief 遥控器连接状态检测
 *
 * 需在 1ms 定时中断中调用（由 TIM24 回调触发）。
 * 若心跳在 RC_TIMEOUT_MS 时间内未更新，则标记断连。
 */
static void Remote_ConnectionCheck(void)
{
    static uint32_t last_heartbeat = 0;
    static int16_t  offline_ms = 0;

    if(rc_heartbeat == last_heartbeat)
    {
        offline_ms++;
        if(offline_ms >= RC_TIMEOUT_MS)
        {
            remoter_DR16.connected = 0;  //超时断连
            offline_ms = RC_TIMEOUT_MS;  //防止溢出
        }
    }
    else
    {
        offline_ms = 0;
        last_heartbeat = rc_heartbeat;
        // connected 已在回调中设为 1，此处无需重复
    }
}

/**
 * @brief TIM24 回调 — 遥控器连接检测
 *
 * 由 IT_Manage 的 TIM_Callback 在 1ms 定时中断中调用。
 * 各任务只需读取 remoter_DR16.connected 即可获取连接状态。
 */
void HAL_TIM24_Callback_remote(void)
{
    Remote_ConnectionCheck();
}
