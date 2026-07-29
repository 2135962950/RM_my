/**bsp_IT_Mange
 * 
 * brief : 中断管理文件
 *         将HAL库提供的可重定义的中断函数在此重定义
 *         为不同的文件提供各种中断回调函数
 *         方便管理
 * 
 * 
*/


#include "tim.h"
#include "test_task.h"
#include "Motor_task.h"
#include "bsp_serial.h"
#include "can_RT.h"
#include "remote.h"
#include "Chassis_task.h"
#include "IMU_task.h"
#include "global_task.h"
#include <fdcan.h>

/*--------------------------------------TIM接收中断回调函数--------------------------------------------*/

//开启接收中断
void TIM_Start_IT()
{
    HAL_TIM_Base_Start_IT(&htim24);
}

//TIM中断回调函数,已经在main.c的//HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)//中调用
void TIM_Callback(TIM_HandleTypeDef *htim)  
{
    if (htim->Instance == TIM24) //1ms定时器中断
    {
        /*--------IMU_task专用---------*/
        HAL_TIM24_Callback_IMU_task();
        /*--------remote专用---------*/
        HAL_TIM24_Callback_remote();
        /*--------test_task专用----------*/
        HAL_TIM24_Callback_test_task();
        /*--------Motor_task专用---------*/
        HAL_TIM24_Callback_Motor_task();
        /*--------global_task专用---------*/
        HAL_TIM24_Callback_global_task();
        /*--------chassis_task专用---------*/
        HAL_TIM24_Callback_chassis_task();
    }
    
}
/*--------------------------------------TIM接收中断回调函数--------------------------------------------*/

/*--------------------------------------UART接收中断回调函数--------------------------------------------*/

//串口空闲中断
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
    if(huart->Instance == UART5)
    {
        HAL_UART5_RxEventCallback(huart, Size);
    }
    // HAL_UART5_RxEventCallback(huart, Size);

}

//串口接收中断
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART1)
    {
        HAL_USART1_RxCpltCallback();
    }
    if(huart->Instance == UART7)
    {
        HAL_UART7_RxCpltCallback();
    }
}

//串口错误中断
void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
    if(huart->Instance == UART5)
    {
        // HAL_UART5_ErrorCallback();
    }
}
/*--------------------------------------UART接收中断回调函数--------------------------------------------*/

/*----------------------------------------FDCAN接收中断回调------------------------------------------------*/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifo0ITs)
{
    /*------------can_RT中CAN接收中断---------------------*/
    HAL_FDCAN_RxFifo0Callback_can_RT(hfdcan, Rxfifo0ITs); 
    /*------------Motor_task中CAN接收中断---------------------*/
    if (hfdcan == &hfdcan1 || hfdcan == &hfdcan2 || hfdcan == &hfdcan3)
    {
        HAL_FDCAN_RxFifo0Callback_Motor_task();  
    }
    /*------------global_task中CAN接收中断--------------------*/
    if (hfdcan == &hfdcan1 || hfdcan == &hfdcan3)
    {
        HAL_FDCAN_RxFifo0Callback_global_task();
    }
    /*------------chassis_task中CAN接收中断--------------------*/
    if (hfdcan == &hfdcan2)
    {
        HAL_FDCAN_RxFifo0Callback_chassis_task();
    }
}
/*----------------------------------------FDCAN接收中断回调------------------------------------------------*/

