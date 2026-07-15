/**
 * ============================================================
 * @file    uart_bsp.c
 * @brief   SBUS/DBUS 遥控器数据接收与解析
 * 
 * 本文件实现了通过 UART5 + DMA + 空闲中断 接收 SBUS 协议
 * 遥控器数据，并解析为结构体供主程序使用的完整流程。
 * ============================================================
 */

#include "bsp_uart.h"
#include "string.h"
#include "bsp_serial.h"
#include <stdlib.h>

remoter_DR16_t remoter_DR16 = rc_Init; // 遥控器数据初始化

/* ======================== 全局变量 ======================== */

/**
 * 原始接收缓冲区
 * 通过 DMA 从 UART5 接收到的 SBUS 原始 25 字节数据存放在这里
 */
uint8_t rx_buff[BUFF_SIZE];


/* ======================== 遥控器数据解析 ======================== */

/**
 * @brief:
 * 把从遥控器接收的原始数据转化为可用数据 
 *        
 * @param rc    解析后遥控器数据指针
 * @param buff  遥控器原始数据指针
 */
void rc_to_remoter(remoter_DR16_t *rc , uint8_t *buff)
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
    memset(rc, 0, sizeof(remoter_DR16_t));//如果任一通道的绝对值超过660，表示接收到异常数据，则将rc结构体的所有内容清零
  }		
}


/* ======================== UART 接收回调函数 ======================== */

// /**
//  * @brief  UART 扩展接收事件回调函数（空闲中断回调）
//  * 
//  * 当使用 HAL_UARTEx_ReceiveToIdle_DMA() 启动接收后，
//  * 每收到一帧数据（UART 总线空闲时），此函数会被自动调用。
//  * 
//  * 这是 STM32H7 HAL 库的弱函数（__weak），
//  * 我们在本文件中重新实现了它，覆盖默认的空实现。
//  * 
//  * 触发条件：
//  *   1. DMA 接收到了指定长度的数据
//  *   2. UART 总线检测到空闲状态（Idle Line）
//  * 
//  * @param huart  触发回调的 UART 句柄指针
//  * @param Size   本次接收到的数据字节数
//  */
// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
// {
//     /* 判断是哪个 UART 触发了回调 */
//     // if(huart->Instance == USART1)
//     // {

//     // }
//     if(huart->Instance == UART7)
//     {
//         HAL_UART7_RxEventCallback();
//     }
//     if(huart->Instance == UART5)
//     {
//         /**
//          * 检查接收到的数据长度是否在合理范围内
//          * 正常情况下 SBUS 一帧就是 25 字节
//          */
//         if (Size <= BUFF_SIZE)
//         {
//             /**
//              * 【关键】重新启动 DMA 接收，准备接收下一帧数据
//              * 
//              * 因为 DMA 配置为 NORMAL 模式（单次传输模式），
//              * 每次接收完成后 DMA 就停止了，需要手动重新启动。
//              * 
//              * 这里在解析之前就重启 DMA，可以最大程度避免丢帧。
//              */
//             HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);

//             /* 解析刚收到的 DBUS 数据帧，结果存入全局变量 remoter_1 */
//             rc_to_remoter(&remoter_DR16, rx_buff);

//             /**
//              * 注意：memset 被注释掉了
//              * 因为每次解析前都会校验帧头帧尾，不清零也没关系
//              * 不清零还能保留上一帧的数据，便于调试
//              */
//             // memset(rx_buff, 0, BUFF_SIZE);
//         }
//         else
//         {
//             /**
//              * 接收数据长度异常（大于 BUFF_SIZE）
//              * 可能是通信错误导致的数据错位
//              * 重启 DMA 并清空缓冲区，重新开始接收
//              */
//             HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
//             memset(rx_buff, 0, BUFF_SIZE);
//         }
//     }
// }

void HAL_UART5_RxEventCallback( uint16_t Size)
{
        /**
         * 检查接收到的数据长度是否在合理范围内
         * 正常情况下 SBUS 一帧就是 25 字节
         */
        if (Size <= BUFF_SIZE)
        {
            /**
             * 【关键】重新启动 DMA 接收，准备接收下一帧数据
             * 
             * 因为 DMA 配置为 NORMAL 模式（单次传输模式），
             * 每次接收完成后 DMA 就停止了，需要手动重新启动。
             * 
             * 这里在解析之前就重启 DMA，可以最大程度避免丢帧。
             */
            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);

            /* 解析刚收到的 DBUS 数据帧，结果存入全局变量 remoter_1 */
            rc_to_remoter(&remoter_DR16, rx_buff);

            /**
             * 注意：memset 被注释掉了
             * 因为每次解析前都会校验帧头帧尾，不清零也没关系
             * 不清零还能保留上一帧的数据，便于调试
             */
            // memset(rx_buff, 0, BUFF_SIZE);
        }
        else
        {
            /**
             * 接收数据长度异常（大于 BUFF_SIZE）
             * 可能是通信错误导致的数据错位
             * 重启 DMA 并清空缓冲区，重新开始接收
             */
            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
            memset(rx_buff, 0, BUFF_SIZE);
        }

}

/* ======================== UART 错误回调函数 ======================== */

/**
 * @brief  UART 错误回调函数
 * 
 * 当 UART 通信发生错误（如帧错误、噪声错误、溢出错误等）时，
 * HAL 库会自动调用此函数。
 * 
 * @param huart  发生错误的 UART 句柄指针
 */
// void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
// {
//     // if(huart->Instance == UART5)
//     // {
//     //     /**
//     //      * 发生错误后，DMA 接收可能已经停止，
//     //      * 需要重新启动 DMA 接收并清空缓冲区，恢复正常的接收状态
//     //      */
//     //     HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
//     //     memset(rx_buff, 0, BUFF_SIZE);
//     // }
//     if(huart->Instance == UART5)
//     {
//         // 1. 先中止当前传输（会清除错误标志）
//         HAL_UART_Abort(&huart5);
        
//         // 2. 清除接收缓冲区
//         memset(rx_buff, 0, BUFF_SIZE);
        
//         // 3. 等待一段时间（防止频繁重启）
//         HAL_Delay(1);
        
//         // 4. 重新启动 DMA 接收
//         HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
//     }
// }
void HAL_UART5_ErrorCallback()
{

/*------------------------------处理方法一--------------------------------------*/
//     //     /**
//     //      * 发生错误后，DMA 接收可能已经停止，
//     //      * 需要重新启动 DMA 接收并清空缓冲区，恢复正常的接收状态
//     //      */
//     //     HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
//     //     memset(rx_buff, 0, BUFF_SIZE);


/*------------------------------处理方法二--------------------------------------*/
        // 1. 先中止当前传输（会清除错误标志）
        HAL_UART_Abort(&huart5);
        
        // 2. 清除接收缓冲区
        memset(rx_buff, 0, BUFF_SIZE);
        
        // 3. 等待一段时间（防止频繁重启）
        HAL_Delay(1);
        
        // 4. 重新启动 DMA 接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
}
