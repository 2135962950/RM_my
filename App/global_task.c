#include "global_task.h"
#include "cmsis_os2.h"
#include "can_RT.h"
#include "pid.h"
#include "remote.h"
#include "IMU_task.h"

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


// static float pid_parm[3] = {0.1 , 0, 0 };

// //PID双环:外环的连续位置信息
static float continuous_angle = 0;    // 连续角度(上电为0)


void StartgiobalTask(void *argument)
{

    (void)argument;
/*--------------------------------------------------初始化--------------------------------------------------------*/
  
    can_filter_init();//can初始化
/*---------------------------6020位置双环--------------------------------*/
    PID_init(&global_6020_yaw_inside , PID_DELTA , global_6020_yaw_inside_param , 16384, 5000);//6020内环速度环PID 增量式
    PID_init(&global_6020_yaw_outside , PID_POSITION , global_6020_yaw_outside_param , 15000, 5000);//6020外环位置PID 位置式
    PID_init(&global_6020_pitch, PID_POSITION, global_6020_pitch_param, 15000.0f, 3000.0f); //pitch 轴
    for(;;)
    {
        DJ_Motor_control(&hfdcan3TxFrame, DJ_GIMBAL_ALL_ID , global_6020_yaw_inside.out,global_6020_pitch.out,0,0);   //大疆0x1FE电机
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
    if(count_0 >= 10)
    {
        count_0 = 0;
        /*--------------------------------6020双环-------------------------------------------------*/
        /*---------------yaw-----------------------*/
        global_6020_yaw_outside.set -= remoter_DR16.ch0 * 8192.0f / 660.0f / 15.0f;   //yaw目标值设定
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
        /*------------------------------6020双环------------------------------------*/
        /*-----------------------------yaw----------------------------------------*/
        PID_calc(&global_6020_yaw_inside ,global_6020_yaw_inside.fdb , global_6020_yaw_inside.set); //yaw内环计算 (双环时使用)

        /*---------------------------pitch-----------------------------------------*/
        PID_calc(&global_6020_pitch ,global_6020_pitch.fdb , global_6020_pitch.set); //pitch轴计算

    /*-----------主动保护程序------------------*/
    if(remoter_DR16.sw1 != 2)
    {
        PID_clear(&global_6020_yaw_inside);     
        PID_clear(&global_6020_yaw_outside);   
        PID_clear(&global_6020_pitch);
        continuous_angle = 0;           //yaw持续角度清0
    }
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


void HAL_FDCAN_RxFifo0Callback_global_task()
{
  /*--------------------------------------------------6020-------------------------------------------------*/
  /*-------------------------------yaw-----------------------------------------------*/
    global_6020_yaw_inside.fdb = DJ_motor[4].speed_rpm * 16384.0f / 320.0f;  //更新6020双环PID 内环的反馈值320映射到16384
    static uint8_t yaw_ecd_ready = 0;
    if (!yaw_ecd_ready && DJ_motor[4].ecd) {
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

