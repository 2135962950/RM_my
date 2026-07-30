#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"

#define R   0.075     //车轮半径
#define Lx  0.28313 / 2.0   //底盘中心到轮子的 纵向半轴距（前后方向的一半）   
#define Ly  0.28275 / 2.0   //底盘中心到轮子的 横向半轮距（左右方向的一半）

void HAL_TIM24_Callback_chassis_task();  //1ms
void HAL_FDCAN_RxFifo0Callback_chassis_task(void);

typedef struct 
{
    uint8_t mode;   //底盘模式
    float vx;       //速度 x
    float vy;       //速度 y
    float w;        //转速 w
    float current_ecd;  //位置云台yaw电机编码器位置
}ChassisState_t;



void chassis_protect();
#endif

