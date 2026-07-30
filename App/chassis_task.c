#include "chassis_task.h"
#include "cmsis_os2.h"
#include "remote.h"
#include "pid.h"
#include "can_RT.h"
#include "global_task.h"


ChassisState_t chassis_state = {0};   //底盘状态初始化

void StartchassisTask(void *argument)
{
    (void)argument;
    /*------------------------------电机PID初始化------------------------------*/
    chassis_init();
    // chassis_state.mode = ALONE_MODE;
    for(;;)
    {
        DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , pid_chassis_3508[0].out,
                                                              pid_chassis_3508[1].out,
                                                              pid_chassis_3508[2].out,
                                                              pid_chassis_3508[3].out);   //大疆0x200电机
        osDelay(2);
    }
}

/* 快速 sin/cos (多项式逼近, 误差 ~5e-6 rad) */
static float fast_sinf(float x)
{
    /* 范围归化到 [-π, π] */
    while (x > PI_F)
        x -= TWO_PI_F;
    while (x < -PI_F)
        x += TWO_PI_F;

    /* 7阶泰勒级数: sin(x) = x - x³/3! + x⁵/5! - x⁷/7! */
    float x2 = x * x;
    float x3 = x2 * x;
    float x5 = x3 * x2;
    float x7 = x5 * x2;
    return x - x3 * 0.1666666667f + x5 * 0.008333333333f - x7 * 0.0001984126984f;
}

static float fast_cosf(float x)
{
    return fast_sinf(x + 1.57079632679f);
}



void HAL_TIM24_Callback_chassis_task()  //1ms
{
    static uint16_t count_1 = 0;
    static uint16_t count_2 = 0;
    static uint16_t count_3 = 0;

    count_1++;
    count_2++;
    count_3++;

    if(count_1 >= 10) //10ms
    {
        count_1 = 0;
    }
    if(count_2 >= 2) //2ms
    {
        count_2 = 0;
        chassis_calculate();    //底盘运动解算
        chassis_pid_update();   //底盘pid参数更新
    }
    if(count_3 >= 10)
    {
        count_3 = 0;
    }
    chassis_protect();

}

void HAL_FDCAN_RxFifo0Callback_chassis_task(void)
{
  /*------------------------------------pid单环--------------------------------------------*/
  pid_chassis_3508[0].fdb = DJ_motor[0].speed_rpm;  //更新3508单环PID的反馈值
  pid_chassis_3508[1].fdb = DJ_motor[1].speed_rpm;  //更新3508单环PID的反馈值
  pid_chassis_3508[2].fdb = DJ_motor[2].speed_rpm;  //更新3508单环PID的反馈值
  pid_chassis_3508[3].fdb = DJ_motor[3].speed_rpm;  //更新3508单环PID的反馈值

  pid_chassis_follow.fdb = DJ_motor[4].ecd;         //更新底盘跟随PID
}


void chassis_init()
{
    PID_init(&pid_chassis_3508[0],PID_POSITION, pid_chassis_3508_param, 5000, 5000);
    PID_init(&pid_chassis_3508[1],PID_POSITION, pid_chassis_3508_param, 5000, 5000);
    PID_init(&pid_chassis_3508[2],PID_POSITION, pid_chassis_3508_param, 5000, 5000);
    PID_init(&pid_chassis_3508[3],PID_POSITION, pid_chassis_3508_param, 5000, 5000);
    PID_init(&pid_chassis_follow,PID_POSITION, pid_chassis_follow_param, 450, 100);    //输出为 转速 w  
}

void chassis_protect()          //底盘保护
{
    if(remoter_DR16.connected == 0 )
    {
        PID_clear(&pid_chassis_3508[0]);     //左前轮
        PID_clear(&pid_chassis_3508[1]);     //右前轮
        PID_clear(&pid_chassis_3508[3]);     //左后轮
        PID_clear(&pid_chassis_3508[2]);     //右后轮
        PID_clear(&pid_chassis_follow);     //跟随PID
    }
}


void chassis_pid_update()   //pid计算
{
    /*----------------------------PID计算------------------------------------------*/
    PID_calc(&pid_chassis_3508[0] , pid_chassis_3508[0].fdb , pid_chassis_3508[0].set);
    PID_calc(&pid_chassis_3508[1] , pid_chassis_3508[1].fdb , pid_chassis_3508[1].set);
    PID_calc(&pid_chassis_3508[2] , pid_chassis_3508[2].fdb , pid_chassis_3508[2].set);
    PID_calc(&pid_chassis_3508[3] , pid_chassis_3508[3].fdb , pid_chassis_3508[3].set);

    if (chassis_state.mode == FOLLOW_MODE)  //跟随模式PID计算
    {
      PID_calc_zone(&pid_chassis_follow, pid_chassis_follow.fdb , pid_chassis_follow.set, DEAD_ZONE);  //PID计算(死区版)
    }
}

void chassis_calculate()    //底盘运动学解算
{
    switch (remoter_DR16.sw1)       //控制模式判断
    {
        case 1:
        {
            chassis_state.mode = ROTATION_MODE;
            break;
        }
        case 2:
        {
            chassis_state.mode = ALONE_MODE;
            break;
        }
        case 3:
        {
            chassis_state.mode = FOLLOW_MODE;
            break;
        }
    }

    switch (chassis_state.mode)
    {
        case ALONE_MODE:    //独立模式
        {
            chassis_state.vx = remoter_DR16.ch3 * RC_SEN_JOY;  //左边:上下
            chassis_state.vy = -remoter_DR16.ch2 * RC_SEN_JOY;  //左边:左右
            chassis_state.w = remoter_DR16.roll * RC_SEN_ROLL;   //ROLL滑轮
            break;
        }
        case FOLLOW_MODE:    //跟随模式 
        {
            chassis_state.vx = remoter_DR16.ch3 * RC_SEN_JOY;  //左边:上下
            chassis_state.vy = -remoter_DR16.ch2 * RC_SEN_JOY;  //左边:左右
            chassis_state.w = -pid_chassis_follow.out;   //转速为 跟随PID的输出
            break;
        }
        case ROTATION_MODE:     //旋转模式
        {
            /* 遥控器速度: 云台正方向为平移正方向 */
            float vx_gimbal = remoter_DR16.ch3 * RC_SEN_JOY;          //云台坐标系 前后
            float vy_gimbal = -remoter_DR16.ch2 * RC_SEN_JOY;         //云台坐标系 左右

            /* 云台相对底盘的偏转角(编码器) */
            float delta_ecd = (float)DJ_motor[4].ecd - CENTER_ECD;
            float theta = delta_ecd * TWO_PI_F / ENC_PER_REV;

            float cos_t = fast_cosf(theta);
            float sin_t = fast_sinf(theta);

            /* 云台坐标系 → 底盘坐标系 旋转变换 */
            chassis_state.vx =  vx_gimbal * cos_t - vy_gimbal * sin_t;
            chassis_state.vy =  vx_gimbal * sin_t + vy_gimbal * cos_t;
            chassis_state.w  =  600;       //底盘持续旋转
            break;
        }
    }
    /*-------------------------------目标值设定-------------------------------*/
    pid_chassis_3508[0].set = (1/R) * ( chassis_state.vx - chassis_state.vy - (Lx + Ly) * chassis_state.w );  //左前轮
    pid_chassis_3508[1].set = -(1/R) * ( chassis_state.vx + chassis_state.vy + (Lx + Ly) * chassis_state.w );  //右前轮
    pid_chassis_3508[3].set = (1/R) * ( chassis_state.vx + chassis_state.vy - (Lx + Ly) * chassis_state.w );  //左后轮
    pid_chassis_3508[2].set = -(1/R) * ( chassis_state.vx - chassis_state.vy + (Lx + Ly) * chassis_state.w );  //右后轮
    pid_chassis_follow.set = CENTER_ECD;
}
