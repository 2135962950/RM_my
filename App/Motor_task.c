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


// static float pid_parm[3] = {30.0, 0.05, 0 };

// 解析 VOFA+ 发来的命令，例如 "Kp:12.34\n"
static char line[64];
static uint8_t vofa_send_flag = 0;  //vofa发送标志位

// // //PID双环:外环的连续位置信息
// static float continuous_angle = 0;    // 连续角度(上电为0)


void StartMotorTask(void *argument)
{
  (void)argument;  // 未使用参数

  /*--------------------------------------------------初始化--------------------------------------------------------*/
  // vofa_init(); 
  // can_filter_init();//can初始化
  /*-------------------------------------------pid初始化-----------------------------------------*/


  /*--------------------------------------------------初始化--------------------------------------------------------*/
  for(;;)
  {
    
    // DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , pid_35008_double_inside.out, 0,0,0);   //大疆0x200电机
    // DJ_Motor_control(&hfdcan3TxFrame, DJ_GIMBAL_ALL_ID , global_6020_yaw_inside.out,global_6020_pitch.out,0,0);   //大疆0x1FE电机
    osDelay(2);

    // 接收vofa数据
    // while (Serial_ReadLine(line, sizeof(line))) 
    // {
    //     if (strncmp(line, "Kp:", 3) == 0) {
    //         global_6020_yaw_outside.Kp = atof(line + 3);
    //     } else if (strncmp(line, "Ki:", 3) == 0) {
    //         global_6020_yaw_outside.Ki = atof(line + 3);
    //     } else if (strncmp(line, "Kd:", 3) == 0) {
    //         global_6020_yaw_outside.Kd = atof(line + 3);
    //     }
    //     // 要加别的命令，加 else if 即可
    // }

    // 给vofa发送数据
    // if(vofa_send_flag == 1)
    // {    
    //   vofa_send_flag = 0;
    //   vofa_JustFloat(global_6020_yaw_outside.set , global_6020_yaw_outside.fdb);  //发送 设定值 和 反馈值
    // }  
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
  }
  if(count_1 >= 2)
  {
    count_1 = 0;
  }
  if(count_2 >= 50)
  {
    count_2 = 0;
    vofa_send_flag = 1;
  }
  /*------------遥控器断连保护-----------------------*/
  // if(remoter_DR16.connected == 0)   //检测遥控器是否断连
  // {
  //     continuous_angle = 0;      //持续角度等于断电前反馈值
  //     PID_clear(&global_6020_yaw_inside);     
  //     PID_clear(&global_6020_yaw_outside);     
  //     PID_clear(&global_6020_pitch);     
  //     PID_clear(&global_6020_pitch);
  // }
}

void HAL_FDCAN_RxFifo0Callback_Motor_task(void)
{

}


