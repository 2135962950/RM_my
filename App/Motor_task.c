#include "can_RT.h"
#include "pid.h"
#include "cmsis_os2.h"
#include "test_task.h"
#include "bsp_serial.h"
#include "vofa.h"
#include "bsp_uart.h"
#include <stdlib.h>   // for atof


float pid_parm[3] = {0 , 0, 0 };

// 解析 VOFA+ 发来的命令，例如 "Kp:12.34\n"
char line[64];
uint8_t vofa_send_flag = 0;  //vofa发送标志位


void StartMotorTask(void *argument)
{
  (void)argument;  // 未使用参数

  /*--------------------------------------------------初始化--------------------------------------------------------*/
  
  /*-------------------------------------------pid初始化-----------------------------------------*/
  // PID_init(&pid_3508_single , PID_POSITION, pid_parm , 5000, 5000);
  PID_init(&pid_35008_double_inside , PID_DELTA , pid_parm , 5000, 5000);

  
  /*--------------------------------------------------初始化--------------------------------------------------------*/
  for(;;)
  {
  
    
    DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , pid_35008_double_inside.out, 0,0,0);   //大疆0x200电机
    osDelay(2);

    // 接收vofa数据
    while (Serial_ReadLine(line, sizeof(line))) {
        if (strncmp(line, "Kp:", 3) == 0) {
            pid_35008_double_inside.Kp = atof(line + 3);
        } else if (strncmp(line, "Ki:", 3) == 0) {
            pid_35008_double_inside.Ki = atof(line + 3);
        } else if (strncmp(line, "Kd:", 3) == 0) {
            pid_35008_double_inside.Kd = atof(line + 3);
        }
        // 要加别的命令，加 else if 即可
    }

    //给vofa发送数据
    if(vofa_send_flag == 1)
  {    
    vofa_send_flag = 0;
    vofa_JustFloat(pid_35008_double_inside.set , pid_35008_double_inside.fdb);

  }  
}
}

void HAL_TIM23_Callback_Motor_task()  //1ms
{
  static uint16_t count_1 = 0;
  static uint16_t count_2 = 0;
  static uint16_t count_3 = 0;
  count_1++;
  count_2++;
  count_3++;
  if(count_1 >= 2)
  {
    count_1 = 0;
  /*------------------------------------pid单环--------------------------------------------*/
    // pid_3508_single.set = remoter_DR16.ch3 * 5000.0f / 660.0f;
    // PID_calc(&pid_3508_single , pid_3508_single.fdb , pid_3508_single.set);
    
  /*----------------------------------pid双环---------------------------------------------*/
  /*内环速度环(增量式PID)*/
    pid_35008_double_inside.set = remoter_DR16.ch3 * 5000.0f / 660.0f;
    PID_calc(&pid_35008_double_inside , pid_35008_double_inside.fdb , pid_35008_double_inside.set);
  }
  if(count_3 >= 10)
  {
    count_3 = 0;
  }
  if(count_2 >= 50)
  {
    count_2 = 0;
    vofa_send_flag = 1;
  }
}

void HAL_FDCAN_RxFifo0Callback_Motor_task(void)
{
  /*------------------------------------pid单环--------------------------------------------*/
  // pid_3508_single.fdb = DJ_motor[0].speed_rpm;

  /*----------------------------------pid双环---------------------------------------------*/
  pid_35008_double_inside.fdb = DJ_motor[0].speed_rpm;
}


