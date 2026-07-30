/**
  ****************************(C) COPYRIGHT 2016 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2016 DJI****************************
  */
#ifndef PID_H
#define PID_H
#include "main.h"

typedef enum 
{
    PID_POSITION = 0,
    PID_DELTA = 1
}PID_MODE;

typedef struct
{
    uint8_t mode;
    //PID 三参数
    float Kp;
    float Ki;
    float Kd;

    float max_out;  //最大输出
    float max_iout; //最大积分输出

    float set;  //设定值
    float fdb;  //反馈值

    float out;
    float Pout;
    float Iout;
    float Dout;
    float Dbuf[3];  //微分项 0最新 1上一次 2上上次
    float error[3]; //误差项 0最新 1上一次 2上上次

} pid_type_def;

/*------------------------------------------------pid结构体声明----------------------------------------------------*/
/*-----------------------------pid单环(速度环[位置式])------------------------------*/
extern pid_type_def pid_3508_single[4] ;
extern pid_type_def pid_2006_single[4];
extern pid_type_def pid_6020_single[4];
extern pid_type_def pid_4310_single[4];
/*-------------------pid双环(内:速度环[增量式]+外:位置环[位置式])----------------------*/
extern pid_type_def pid_35008_double_inside[4];
extern pid_type_def pid_35008_double_outside[4];

extern pid_type_def pid_6020_double_inside[4];
extern pid_type_def pid_6020_double_outside[4];

/*------------------------------------------------pid结构体声明----------------------------------------------------*/

/*-----------------------底盘PID--------------------------*/
extern pid_type_def pid_chassis_3508[4];  
extern float pid_chassis_3508_param[3];
 
extern pid_type_def pid_chassis_follow;
extern float pid_chassis_follow_param[3];


/*-----------------云台PID---------------------*/
extern pid_type_def global_6020_yaw_inside; 
extern float global_6020_yaw_inside_param[3]; //yaw
extern pid_type_def global_6020_yaw_outside; 
extern float global_6020_yaw_outside_param[3]; //yaw

extern pid_type_def global_6020_pitch; 
extern float global_6020_pitch_param[3]; //pitch



/**
  * @brief          pid struct data init
  * @param[out]     pid: PID struct data point
  * @param[in]      mode: PID_POSITION: normal pid
  *                 PID_DELTA: delta pid
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid max out
  * @param[in]      max_iout: pid max iout
  * @retval         none
  */
/**
  * @brief          pid struct data init
  * @param[out]     pid: PID结构数据指针
  * @param[in]      mode: PID_POSITION:普通PID
  *                 PID_DELTA: 差分PID
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid最大输出
  * @param[in]      max_iout: pid最大积分输出
  * @retval         none
  */
extern void PID_init(pid_type_def *pid, PID_MODE mode, const float PID[3], float max_out, float max_iout);

/**
  * @brief          pid calculate 
  * @param[out]     pid: PID struct data point
  * @param[in]      ref: feedback data 
  * @param[in]      set: set point
  * @retval         pid out
  */
/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
extern float PID_calc(pid_type_def *pid, float ref, float set);

/**
  * @brief          pid计算 (误差死区版)
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
extern float PID_calc_zone(pid_type_def *pid, float ref, float set, float zone);


/**
  * @brief          pid out clear
  * @param[out]     pid: PID struct data point
  * @retval         none
  */
/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @retval         none
  */
extern void PID_clear(pid_type_def *pid);

#endif
