#include "global_task.h"
#include "cmsis_os2.h"
#include "can_RT.h"
#include "pid.h"
#include "remote.h"
#include "IMU_task.h"

// static float pid_parm[3] = {0.1 , 0, 0 };

//PID双环:外环的连续位置信息
// static float continuous_angle = 0;    // 连续角度(上电为0)


void StartgiobalTask(void *argument)
{

    (void)argument;
/*--------------------------------------------------初始化--------------------------------------------------------*/
  
    // can_filter_init();//can初始化
/*---------------------------6020位置双环--------------------------------*/
    // PID_init(&global_6020_yaw_inside , PID_DELTA , global_6020_yaw_inside_param , 16384, 5000);//6020内环速度环PID 增量式
    // PID_init(&global_6020_yaw_outside , PID_POSITION , global_6020_yaw_outside_param , 15000, 5000);//6020外环位置PID 位置式
    for(;;)
    {
        // DJ_Motor_control(&hfdcan3TxFrame, DJ_GIMBAL_ALL_ID , pid_6020_double_inside[0].out, 0,0,0);   //大疆0x1FE电机

        osDelay(2);
    }

}


void HAL_TIM24_Callback_global_task()
{
    static int16_t count_0 = 0;
    static int16_t count_1 = 0;
    static int16_t count_2 = 0;
    count_0++;
    count_1++;
    count_2++;


    if(count_2 >= 1)
    {
        count_2 = 0;
    }
    if(count_1 >= 2)
    {
        count_1 = 0;
    /*------------------------------云台6020双环------------------------------------*/
        // pid_6020_double_inside[0].set = remoter_DR16.ch0 * 16384.0f / 660.0f ;  //控制电流16384 反馈速度 320
        // //保护程序
        // if(remoter_DR16.sw1 != 2)
        // {
        //     PID_clear(&pid_6020_double_inside[0]);     
        //     PID_clear(&pid_6020_double_inside[1]);     
        //     PID_clear(&pid_6020_double_outside[0]);     
        //     PID_clear(&pid_6020_double_outside[1]);            
        // }
        // PID_calc(&pid_6020_double_inside[0] , pid_6020_double_inside[0].fdb , pid_6020_double_inside[0].set); //内环计算 
    }
    if(count_0 >= 10)
    {
        count_0 = 0;
        /*--------------------------------云台6020双环-------------------------------------------------*/
        // pid_6020_double_outside[0].set = (remoter_DR16.ch0 + 660) * 8192.0f / 660.0f;
        //外环输出值为内环设定值
        // pid_6020_double_inside[0].set = PID_calc(&pid_6020_double_outside[0],pid_6020_double_outside[0].fdb,pid_6020_double_outside[0].set);
    }
    // if(remoter_DR16.connected == 0)
    // {
    //     PID_clear(&pid_6020_double_inside[0]);     
    //     PID_clear(&pid_6020_double_inside[1]);     
    //     PID_clear(&pid_6020_double_outside[0]);     
    //     PID_clear(&pid_6020_double_outside[1]);            
    // }
}


void HAL_FDCAN_RxFifo0Callback_global_task()
{
  /*--------------------------------------------云台6020-------------------------------------------------*/
    // pid_6020_double_inside[0].fdb = DJ_motor[4].speed_rpm * 16384.0f / 320.0f;  //更新6020双环PID 内环的反馈值
    // int16_t delta = DJ_motor[4].ecd - DJ_motor[4].last_ecd;  //计算位置变化量
    // if(delta > 4096)//如果位置变化量大于4096 (即正方向转超过半圈)
    // {
    //   delta -= 8192;   // 正向过零
    // }
    // else if (delta < -4096)
    // {
    //   delta += 8192;   // 负向过零
    // }
    // continuous_angle += delta;
    // pid_6020_double_outside[0].fdb = continuous_angle; //更新6020外环PID的反馈值
}

