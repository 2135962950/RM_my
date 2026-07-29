#include "can_RT.h"
#include "pid.h"
#include "cmsis_os2.h"
#include "test_task.h"
#include "bsp_serial.h"
#include "vofa.h"
#include "remote.h"
#include <stdlib.h>   // for atof

//限幅函数 非对称限幅
#define Limit(input, max, min)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < min) \
        {                      \
            input = min;      \
        }                      \
    }


static float pid_parm[3] = {30.0, 0.05, 0 };

// 解析 VOFA+ 发来的命令，例如 "Kp:12.34\n"
static char line[64];
static uint8_t vofa_send_flag = 0;  //vofa发送标志位

// //PID双环:外环的连续位置信息
static float continuous_angle = 0;    // 连续角度(上电为0)


void StartMotorTask(void *argument)
{
  (void)argument;  // 未使用参数

  /*--------------------------------------------------初始化--------------------------------------------------------*/
  vofa_init(); 
  can_filter_init();//can初始化
  /*-------------------------------------------pid初始化-----------------------------------------*/
  /*--------------------------3508单环速度环测试----------------------------*/
  // PID_init(&pid_3508_single , PID_POSITION, pid_parm , 5000, 5000);  //3508单环PID 位置式
  /*--------------------------3508位置双环测试----------------------------*/
  // PID_init(&pid_35008_double_inside , PID_DELTA , pid_parm , 5000, 5000);//3508内环位置速度环PID 增量式
  // PID_init(&pid_35008_double_outside , PID_POSITION , pid_parm , 5000, 5000);//3508外环位置位置环PID 位置式
  /*---------------------------6020位置双环测试--------------------------------*/
  PID_init(&global_6020_yaw_inside , PID_DELTA , global_6020_yaw_inside_param , 16384, 5000);//6020内环速度环PID 增量式
  PID_init(&global_6020_yaw_outside , PID_POSITION , global_6020_yaw_outside_param , 15000, 5000);//6020外环位置PID 位置式
  PID_init(&global_6020_pitch, PID_POSITION, pid_parm, 15000.0f, 3000.0f); //pitch 轴
  /*--------------------------------------------------初始化--------------------------------------------------------*/
  for(;;)
  {
    
    // DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , pid_35008_double_inside.out, 0,0,0);   //大疆0x200电机
    DJ_Motor_control(&hfdcan3TxFrame, DJ_GIMBAL_ALL_ID , global_6020_yaw_inside.out,global_6020_pitch.out,0,0);   //大疆0x1FE电机
    osDelay(2);

    // 接收vofa数据
    while (Serial_ReadLine(line, sizeof(line))) 
    {
        if (strncmp(line, "Kp:", 3) == 0) {
            global_6020_pitch.Kp = atof(line + 3);
        } else if (strncmp(line, "Ki:", 3) == 0) {
            global_6020_pitch.Ki = atof(line + 3);
        } else if (strncmp(line, "Kd:", 3) == 0) {
            global_6020_pitch.Kd = atof(line + 3);
        }
        // 要加别的命令，加 else if 即可
    }

    // 给vofa发送数据
    if(vofa_send_flag == 1)
  {    
    vofa_send_flag = 0;
    vofa_JustFloat(global_6020_pitch.set , global_6020_pitch.fdb);  //发送 设定值 和 反馈值
  }  
  }
}

void HAL_TIM24_Callback_Motor_task()  //1ms
{
  static uint16_t count_1 = 0;
  static uint16_t count_2 = 0;
  static uint16_t count_3 = 0;
  count_1++;
  count_2++;
  count_3++;

  if(count_3 >= 10)
  {
    count_3 = 0;
  /*----------------------------------3508双环---------------------------------------------*/
  /*外环位置环(位置式PID)*/
    // // pid_35008_double_outside.set = (remoter_DR16.ch0 + 660) * 8200.0f / 1320.0f;  //外环设定值(双环时使用)--单圈
    // // pid_35008_double_outside.set = (remoter_DR16.ch0 + 660) * 8200.0f / 660.0f;  //外环设定值(双环时使用)--双圈
    // pid_35008_double_outside.set = (remoter_DR16.ch0 + 660) * 8200.0f / 330.0f;  //外环设定值(双环时使用)--四圈
    // pid_35008_double_inside.set = PID_calc(&pid_35008_double_outside, pid_35008_double_outside.fdb, pid_35008_double_outside.set);  //外环计算后放入内环设定值
    /*--------------------------------6020双环-------------------------------------------------*/
    /*---------------yaw-----------------------*/
    global_6020_yaw_outside.set -= remoter_DR16.ch0 * 8192.0f / 660.0f / 15.0f;
    // 外环输出值为内环设定值
    global_6020_yaw_inside.set = PID_calc(&global_6020_yaw_outside,global_6020_yaw_outside.fdb,global_6020_yaw_outside.set);
    /*--------------pitch--------------------------*/
    global_6020_pitch.set -= remoter_DR16.ch1 * 20.0f / 660.0f;           // pitch轴设定值 
    if(global_6020_pitch.set == 0)            
    {
      global_6020_pitch.set = 6900;                                 //pitch初始位置 6900
    }
    else
    {
      Limit(global_6020_pitch.set, 7450, 6100);                              //pitch轴限幅: 6100~7450
    }
  }
  if(count_1 >= 2)
  {
    count_1 = 0;
  /*------------------------------------pid单环--------------------------------------------*/
    // pid_3508_single.set = remoter_DR16.ch3 * 5000.0f / 660.0f;
    // PID_calc(&pid_3508_single , pid_3508_single.fdb , pid_3508_single.set);
    
  /*----------------------------------pid双环---------------------------------------------*/
  /*内环速度环(增量式PID)*/
    // pid_35008_double_inside.set = remoter_DR16.ch3 * 5000.0f / 660.0f;  //内环设定值(单环时使用)
    // PID_calc(&pid_35008_double_inside , pid_35008_double_inside.fdb , pid_35008_double_inside.set); //内环计算(单环时使用)

    // PID_calc(&pid_35008_double_inside , pid_35008_double_inside.fdb , pid_35008_double_inside.set); //内环计算 (双环时使用)

    /*------------------------------6020双环------------------------------------*/
    /*-----------------------------yaw----------------------------------------*/
    // global_6020_yaw_inside.set = -remoter_DR16.ch0 * 16384.0f / 660.0f / 2.0;  //控制电流16384 反馈速度 320
    PID_calc(&global_6020_yaw_inside ,global_6020_yaw_inside.fdb , global_6020_yaw_inside.set); //yaw内环计算 (双环时使用)
    /*---------------------------pitch-----------------------------------------*/
    PID_calc(&global_6020_pitch ,global_6020_pitch.fdb , global_6020_pitch.set); //pitch轴计算

    /*-----------主动保护程序------------------*/
    if(remoter_DR16.sw1 != 2)
    {
        continuous_angle = global_6020_yaw_inside.fdb;      //持续角度等于断电前反馈值
        PID_clear(&global_6020_yaw_inside);     
        PID_clear(&global_6020_yaw_outside);   
        PID_clear(&global_6020_pitch);
        continuous_angle = 0;           //yaw持续角度清0
    }
  }
  if(count_2 >= 50)
  {
    count_2 = 0;
    vofa_send_flag = 1;
  }
  /*------------遥控器断连保护-----------------------*/
  if(remoter_DR16.connected == 0)   //检测遥控器是否断连
  {
      continuous_angle = 0;      //持续角度等于断电前反馈值
      PID_clear(&global_6020_yaw_inside);     
      PID_clear(&global_6020_yaw_outside);     
      PID_clear(&global_6020_pitch);     
      PID_clear(&global_6020_pitch);
  }
}

void HAL_FDCAN_RxFifo0Callback_Motor_task(void)
{
  /*--------------------------------------------3508电机-----------------------------------------------------*/
  /*------------------------------------3508pid单环--------------------------------------------*/
  // pid_3508_single.fdb = DJ_motor[0].speed_rpm;  //更新3508单环PID的反馈值
  /*----------------------------------3508pid双环---------------------------------------------*/
  // int16_t delta = DJ_motor[0].ecd - DJ_motor[0].last_ecd;  //计算位置变化量
  // if(delta > 4100)//如果位置变化量大于4100 (即正方向转超过半圈)
  // {
  //   delta -= 8200;   // 正向过零
  // }
  // else if (delta < -4100)
  // {
  //   delta += 8200;   // 负向过零
  // }
  // continuous_angle += delta;
  // pid_35008_double_outside.fdb = continuous_angle; //更新3508内环PID的反馈值
  // pid_35008_double_inside.fdb = DJ_motor[0].speed_rpm; //更新3508内环PID的反馈值

  /*--------------------------------------------------6020-------------------------------------------------*/
  /*-------------------------------yaw-----------------------------------------------*/
    global_6020_yaw_inside.fdb = DJ_motor[4].speed_rpm * 16384.0f / 320.0f;  //更新6020双环PID 内环的反馈值320映射到16384
    static uint8_t yaw_ecd_ready = 0;
    if (!yaw_ecd_ready) {
        // 第一帧：last_ecd 被宏设为了 BSS 的 0，需要覆盖为真实值
        DJ_motor[4].last_ecd = DJ_motor[4].ecd;
        yaw_ecd_ready = 1;
        // 不计算 delta，continuous_angle 保持为 0
    } else {
        int16_t delta = DJ_motor[4].ecd - DJ_motor[4].last_ecd;
        if (delta > 4096) {
            delta -= 8192;
        } else if (delta < -4096) {
            delta += 8192;
        }
        continuous_angle += delta;
    }
    global_6020_yaw_outside.fdb = continuous_angle;

    /*---------------------------------pitch---------------------------------------*/
    global_6020_pitch.fdb = DJ_motor[5].ecd;  //更新6020双环PID 内环的反馈值

}


