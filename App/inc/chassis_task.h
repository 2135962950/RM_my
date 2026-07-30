#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"

#define R           0.075          //车轮半径
#define Lx          0.28313 / 2.0  //底盘中心到轮子的 纵向半轴距（前后方向的一半）
#define Ly          0.28275 / 2.0  //底盘中心到轮子的 横向半轮距（左右方向的一半）
#define RC_SEN_JOY  0.5f           //遥控器摇杆灵敏度
#define RC_SEN_ROLL 1.0f           //遥控器ROLL滑轮灵敏度
#define CENTER_ECD  2714            //云台yaw编码器正向参考值(云台指向底盘正前方时的ecd)
#define DEAD_ZONE   30              //底盘跟随PID的误差 死区

void HAL_TIM24_Callback_chassis_task();  //1ms
void HAL_FDCAN_RxFifo0Callback_chassis_task(void);

typedef enum
{
    ALONE_MODE = 0 ,         //独立运行模式
    FOLLOW_MODE = 1 ,        //跟随云台模式
    ROTATION_MODE = 2        //旋转模式
    
}chassis_mode;

typedef struct 
{
    chassis_mode mode;   //底盘模式
    float vx;       //速度 x
    float vy;       //速度 y 
    float w;        //转速 w
    float current_ecd;  //位置云台yaw电机编码器位置
}ChassisState_t;

void chassis_init();    //底盘初始化
void chassis_protect();   //底盘保护
void chassis_pid_update();   //底盘pid更新
void chassis_calculate();




#endif

