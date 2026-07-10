#include "test_task.h"
#include "ws2812.h"
#include "cmsis_os2.h"
#include "key.h"
#include "Serial.h"
#include "BMI088driver.h"
#include "bsp_rc.h"   /* 引入 SBUS 遥控器解析相关定义 */

uint8_t data = 0;
HAL_StatusTypeDef RX_FLAG;

int8_t r = 0, g = 0, b = 0;

float gyro[3], accel[3], temp;

void StarttestTask(void *argument)
{
  /* USER CODE BEGIN StarttestTask */
  /* Infinite loop */

  // Serial_Init();

    //BMI
    // while(BMI088_init())
    // {
    //     ;
    // }

      /**
   * ============================================================
   * 启动 UART5 的 DMA + 空闲中断接收
   * ============================================================
   * 
   * HAL_UARTEx_ReceiveToIdle_DMA() 是 STM32H7 HAL 库提供的高级函数，
   * 它做了以下事情：
   * 
   * 1. 配置 DMA，将 UART5 接收到的数据自动搬运到 rx_buff 缓冲区
   * 2. 使能 UART 空闲中断（Idle Line Interrupt）
   * 3. 当一帧数据接收完毕（总线空闲）时，触发空闲中断
   * 4. 在中断服务函数中，HAL 库会调用回调函数：
   *    HAL_UARTEx_RxEventCallback()
   * 
   * 参数说明：
   *   &huart5    - UART5 的句柄
   *   rx_buff    - 接收缓冲区（25 字节，正好一帧 SBUS 数据）
   *   BUFF_SIZE  - 期望接收的字节数（25）
   * 
   * 注意：USART1 和 UART8 的接收被注释掉了，当前只使用 UART5
   */
  // HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buff, BUFF_SIZE);
  // HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
  // HAL_UARTEx_ReceiveToIdle_DMA(&huart8, rx_buff, BUFF_SIZE);


 // 在这里设断点，看 ret 的值：
 // HAL_OK(0x00) = 正常
 // HAL_ERROR(0x01) = 错误
 // HAL_BUSY(0x02) = 忙碌
 // HAL_TIMEOUT(0x03) = 超时


  for(;;)
  { 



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

      // WS2812_Ctrl(r,g,b);
      // osDelay(100);

      WS2812_Ctrl(0,0,0);
      osDelay(10);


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
    

    // //串口测试代码
    // Serial_Printf("Hello, World!\r\n");
    // osDelay(10);
    // HAL_UART_Receive(&huart7, &data, 1, 1000);
    // Serial_Printf("%d\r\n",data);
    // osDelay(10);
    

    // //IMU测试代码
    //   BMI088_read(gyro, accel, &temp);
    //   osDelay(10);

  }
  /* USER CODE END StarttestTask */
}

void HAL_TIM_23(void)
{
    static uint16_t counter = 0; // 定义一个静态计数器变量
    counter++; // 每次中断发生时计数器加1
    if(counter >= 1000) 
    {
      counter = 0;
      // r += 100;
      // g = 100;
      // b = 100;
    }
}



