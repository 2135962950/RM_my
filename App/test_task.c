#include "test_task.h"
#include "bsp_ws2812.h"
#include "cmsis_os2.h"
#include "bsp_key.h"
#include "bsp_serial.h"
#include "BMI088driver.h"
#include "remote.h"
#include "can_RT.h"
#include "vofa.h"
#include "IMU_task.h"
#include <fdcan.h>
#include <stdlib.h>   // for atof


uint32_t ssy = 0;

// int8_t r = 0, g = 0, b = 0;

// static float gyro[3], accel[3], temp;


// float vel = 0;
// float pos = 0;

int16_t speed[4] = {0};

static uint8_t vofa_send_flag = 0;  //vofa发送标志位



void StarttestTask(void *argument)
{
  /* USER CODE BEGIN StarttestTask */
  /* Infinite loop */

  (void)argument;  // 未使用参数

  /*-----------------------------------------------------初始化---------------------------------------------------*/
  /*串口*/
  // Serial_Init();
  vofa_init();

  //BMI初始化
  // while(BMI088_init())
  // {
  //     ;
  // }

  /*CAN*/
  // can_filter_init(); //CAN初始化

  // DM_Motor_Enable(&hfdcan1TxFrame , DM_MODE_POS , DM_CAN_ID_M1);//达秒电机使能

  /*遥控器接收*/
  // HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);


  /*-------------------------------------------------------初始化---------------------------------------------------*/


  for(;;)
  { 

    // ssy++;
    osDelay(2);
    //给vofa发送数据
    if(vofa_send_flag == 1)
    {
      vofa_send_flag = 0;
      // DIAG: 发送 6 个 float — gyro_comp[3] + bias_est[3]
      // 发送 yaw + pitch 角度 (deg), 观察漂移
      // vofa_JustFloat(imu_data.yaw * 57.29578f, imu_data.roll * 57.29578f);
    }  


    /*------------------------vofa测试代码----------------------------------*/
    //
    // // 循环读取所有待处理的行
    // while (Serial_ReadLine(line, sizeof(line))) {
    //     if (strncmp(line, "Kp:", 3) == 0) {
    //         kp = atof(line + 3);
    //     } else if (strncmp(line, "Ki:", 3) == 0) {
    //         ki = atof(line + 3);
    //     } else if (strncmp(line, "Kd:", 3) == 0) {
    //         kd = atof(line + 3);
    //     }
    //     // 以后想加别的命令，加 else if 即可
    // }

    // vofa_JustFloat(ssy , 3.14159);
    // osDelay(100);

    /*------------------------vofa测试代码----------------------------------*/


    //遥控控制大疆电机
    // DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , speed[0],0,0,0);   //底盘电机
    // DJ_Motor_control(&hfdcan3TxFrame, DJ_GIMBAL_ALL_ID , speed[0],speed[1],0,0);    //云台电机
    // osDelay(2);


    // // //遥控控制达秒电机
    //速度模式控制
    // DM_Motor_speed_control(&hfdcan1TxFrame, DM_CAN_ID_M1, speed[0]);
    // osDelay(1);
    //MIT模式控制
    // DM_Motor_MIT_control(&hfdcan1TxFrame , DM_CAN_ID_M1 , pos ,2 , 5, 0.8 , 0);
    // osDelay(2);
    // 位置速度模式
    // DM_Motor_POS_control(&hfdcan1TxFrame , DM_CAN_ID_M1 , pos , vel);
    // osDelay(2);


    /*ws2812测试代码*/
    // WS2812_Ctrl(r, g, b);
      // r++;
      // g += 5;
      // b += 10;
      // HAL_Delay(1);
      // r++;g++;b++;
      // osDelay(100);
      // WS2812_Ctrl(200, 0, 0);
      // osDelay(100);
      // WS2812_Ctrl(0, 200, 0);
      // osDelay(100);
      // WS2812_Ctrl(0, 0, 200);
      // osDelay(100);


    // /*按键测试代码*/
    // KeyEvent event = KEY_Scan();
    // switch (event)
    // {
    // case KEY_SHORT_PRESS:
    //       WS2812_Ctrl(0, 255, 0); // 短按时设置为绿色
    //       osDelay(500); // 延时 500ms
    //       WS2812_Ctrl(0, 0, 0); // 关闭 LED
    //       break;
    // case KEY_LONG_PRESS:
    //       // 处理长按事件
    //       WS2812_Ctrl(255, 0, 0); // 长按时设置为红色
    //       osDelay(500); // 延时 500ms
    //       WS2812_Ctrl(0, 0, 0); // 关闭 LED
    //       break;
    // default:
    //       break;
    // }
    

    // 串口测试代码
    // Serial_Printf("Hello, World!\r\n");
    // Serial_Printf("%d",Serial_RxData);
    // osDelay(300);
    

    // //IMU测试代码
    //   BMI088_read(gyro, accel, &temp);
    //   osDelay(10);

  }
  /* USER CODE END StarttestTask */
}

void HAL_TIM24_Callback_test_task(void)
{
    static uint16_t count_0 = 0; // 定义一个静态计数器变量
    static uint16_t count_1 = 0;
    count_0++; // 每次中断发生时计数器加1
    count_1++;
    if(count_0 >= 5) 
    {
      count_0 = 0;
      /*遥控器控制大疆电机*/
      // speed[0] = (remoter_DR16.ch3) * 5000.0f / 660.0f;
      // speed[1] = (remoter_DR16.ch1) * 5000.0f / 660.0f;
      // if(remoter_DR16.sw1 != 2)
      // {
      //   speed[0] = 0;
      //   speed[1] = 0;
      // }
      /*MIT控制达秒电机*/
      // pos = sint_to_float((remoter_DR16.ch2 * 2048.0f / 660.0f) , -3.14f , 3.14f , 12);
      /*POS模式控制达秒电机*/
      // vel = sint_to_float((remoter_DR16.ch2 * 2048.0f / 660.0f) , -20.0f , 20.0f , 12);//左手左右控速
      // pos = sint_to_float((remoter_DR16.ch1 * 2048.0f / 660.0f) , -3.14f , 3.14f , 12);//右手上下旋转

      if(speed[0] > 5000)
      {
        speed[0] = 5000;
      }
      else if (speed[0] < -5000)
      {
        speed[0] = -5000;
      }
      
      // r += 100;
      // g = 100;
      // b = 100;
    }
    if(count_1 >= 10)
    {
      count_1 = 0;
      vofa_send_flag = 1;
    }
}



