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


static float pid_parm[3] = {0.1 , 0, 0 };

/* 云台状态 (全局) */
GimbalState_t gimbal_state = {0};
static volatile uint8_t pitch_init = 1;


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
        /*---------------yaw (绝对角度控制)-----------------------*/
        yaw_pid_update(); //pid数据更新 yaw
        /*--------------pitch--------------------------*/
        // pitch_pid_update(); //pid数据更新 pitch
    }
    if(count_1 >= 2)
    {
        count_1 = 0;
        /*------------------------------6020双环------------------------------------*/
        /*-----------------------------yaw----------------------------------------*/
        PID_calc(&global_6020_yaw_inside ,global_6020_yaw_inside.fdb , global_6020_yaw_inside.set); //yaw内环计算 (双环时使用)

        /*---------------------------pitch-----------------------------------------*/
        pitch_pid_update(); //pid数据更新 pitch
        PID_calc(&global_6020_pitch ,global_6020_pitch.fdb , global_6020_pitch.set); //pitch轴计算
    }

    /*------------云台保护-----------------------*/
    global_protect();
}


void HAL_FDCAN_RxFifo0Callback_global_task()
{
  /*--------------------------------------------------6020-------------------------------------------------*/
  /*-------------------------------yaw-----------------------------------------------*/
    global_6020_yaw_inside.fdb = DJ_motor[4].speed_rpm * 16384.0f / 320.0f;  //更新6020双环PID 内环的反馈值320映射到16384
    /* yaw 外环反馈值已在 TIM 回调中由 IMU 解缠绕计算, 此处不再更新 */
}




float imu_to_ecd_pitch(float roll , float max, float min)  //pitch轴陀螺仪roo映射到编码器位置
{
    float pitch_ecd = 1388.8889 * roll + 7061.111;       //映射
    Limit(pitch_ecd, max, min);                               //限幅
    return pitch_ecd;
}

void global_protect()
{
    /*------------遥控器断连保护-----------------------*/
    if(remoter_DR16.connected == 0 || remoter_DR16.sw1 != 2)   //检测遥控器是否断连 or 主动保护
    {
        pitch_init = 1;                 // 退出保护后重新同步目标值 pitch                 
        gimbal_state.sync_flag = 1;     // 退出保护后重新同步目标值 yaw
        PID_clear(&global_6020_yaw_inside);
        PID_clear(&global_6020_yaw_outside);
        PID_clear(&global_6020_pitch);
    }

}

void yaw_pid_update()
{
    if(IMU_init_OK == 0) return;  //判断IMU是否初始化

        /* 1. IMU yaw 解缠绕 → 连续角度 (rad) */
        if (!gimbal_state.init_flag)
        {
            gimbal_state.last_imu_yaw       = imu_data.yaw;
            gimbal_state.continuous_yaw_rad = imu_data.yaw;
            gimbal_state.init_flag          = 1;
            gimbal_state.sync_flag          = 1;   // 首次上电同步目标值
        }
        else
        {
            float delta = imu_data.yaw - gimbal_state.last_imu_yaw;
            if (delta > PI_F)
                delta -= TWO_PI_F;  
            else if (delta < -PI_F)
                delta += TWO_PI_F;
            gimbal_state.continuous_yaw_rad += delta;
            gimbal_state.last_imu_yaw = imu_data.yaw;
        }

        /* 2. 映射到编码器 ticks, 作为外环反馈值 */
        float imu_yaw_ticks = gimbal_state.continuous_yaw_rad
                            * (ENC_PER_REV / TWO_PI_F);
        global_6020_yaw_outside.fdb = imu_yaw_ticks;

        /* 3. 遥控器 ch0 → 连续角度值指令 → 连续角度累加 */
        float rate_cmd = (float)remoter_DR16.ch0 / RC_MAX
                       * MAX_YAW_RATE_TICK;                     /* ticks/s */
        gimbal_state.target_yaw_ticks -= rate_cmd * YAW_SEN;

        /* 4. 退出保护模式后同步 target 到当前位置, 防止跳动 */
        if (gimbal_state.sync_flag)
        {
            gimbal_state.target_yaw_ticks = imu_yaw_ticks;
            gimbal_state.sync_flag = 0;
        }

        global_6020_yaw_outside.set = gimbal_state.target_yaw_ticks;

        /* 5. 外环位置 PID → 内环速度设定值 */
        global_6020_yaw_inside.set = PID_calc(&global_6020_yaw_outside,
                                              global_6020_yaw_outside.fdb,
                                              global_6020_yaw_outside.set);
}

void pitch_pid_update()
{
    if(IMU_init_OK == 0) return;  //判断IMU是否初始化


    global_6020_pitch.set -= remoter_DR16.ch1 * PITCH_SEN / RC_MAX;           // pitch轴设定值 
    global_6020_pitch.fdb = imu_to_ecd_pitch(imu_data.roll, PITCH_ECD_MAX, PITCH_ECD_MIN);    //反馈值更新
    if(pitch_init == 1 && DJ_motor[5].ecd != 0)                         //复位或遥控器重连后
    {
      pitch_init = 0;
      global_6020_pitch.set = global_6020_pitch.fdb;                       //pitch初始位置为当前位置
    }
    else
    {
      Limit(global_6020_pitch.set, PITCH_ECD_MAX, PITCH_ECD_MIN);     //pitch轴目标值限幅: 6100~7450
    }
}
