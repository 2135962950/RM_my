#include "Chassis_task.h"
#include "cmsis_os2.h"
#include "remote.h"
#include "pid.h"
#include "can_RT.h"

float pid_3508_parm[3] = {9.4117, 0.2353, 0}; //PID参数
static float vx,vy,w;  //底盘运动方向
static float R = 0.075;    //车轮半径
static float Lx = 0.28313 / 2.0;   //底盘中心到轮子的 纵向半轴距（前后方向的一半）
static float Ly = 0.28275 / 2.0;   //底盘中心到轮子的 横向半轮距（左右方向的一半）

void StartchassisTask(void *argument)
{
    (void)argument;
    /*------------------------------电机PID初始化------------------------------*/
    PID_init(&pid_3508_single[0],PID_POSITION, pid_3508_parm, 5000, 5000);
    PID_init(&pid_3508_single[1],PID_POSITION, pid_3508_parm, 5000, 5000);
    PID_init(&pid_3508_single[2],PID_POSITION, pid_3508_parm, 5000, 5000);
    PID_init(&pid_3508_single[3],PID_POSITION, pid_3508_parm, 5000, 5000);

    for(;;)
    {
        DJ_Motor_control(&hfdcan2TxFrame, DJ_CHASSIS_ALL_ID , pid_3508_single[0].out,
                                                              pid_3508_single[1].out,
                                                              pid_3508_single[2].out,
                                                              pid_3508_single[3].out);   //大疆0x200电机
        osDelay(2);
    }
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
        vx = remoter_DR16.ch3;  //左边:上下
        vy = -remoter_DR16.ch2;  //左边:左右
        // w = -remoter_DR16.ch0;   //右边:左右
        /*-------------------------------目标值设定-------------------------------*/
        pid_3508_single[0].set = (1/R) * ( vx - vy - (Lx + Ly) * w );  //左前轮
        pid_3508_single[1].set = -(1/R) * ( vx + vy + (Lx + Ly) * w );  //右前轮
        pid_3508_single[3].set = (1/R) * ( vx + vy - (Lx + Ly) * w );  //左后轮
        pid_3508_single[2].set = -(1/R) * ( vx - vy + (Lx + Ly) * w );  //右后轮
        if(remoter_DR16.sw1 != 2)
        {
            PID_clear(&pid_3508_single[0]);     //左前轮
            PID_clear(&pid_3508_single[1]);     //右前轮
            PID_clear(&pid_3508_single[3]);     //左后轮
            PID_clear(&pid_3508_single[2]);     //右后轮

        }
        /*----------------------------PID计算------------------------------------------*/
        PID_calc(&pid_3508_single[0] , pid_3508_single[0].fdb , pid_3508_single[0].set);
        PID_calc(&pid_3508_single[1] , pid_3508_single[1].fdb , pid_3508_single[1].set);
        PID_calc(&pid_3508_single[2] , pid_3508_single[2].fdb , pid_3508_single[2].set);
        PID_calc(&pid_3508_single[3] , pid_3508_single[3].fdb , pid_3508_single[3].set);
    }
    if(count_3 >= 10)
    {
        count_3 = 0;
    }

    if(remoter_DR16.connected == 0) //遥控器在线检测
    {
        PID_clear(&pid_3508_single[0]);     //左前轮
        PID_clear(&pid_3508_single[1]);     //右前轮
        PID_clear(&pid_3508_single[3]);     //左后轮
        PID_clear(&pid_3508_single[2]);     //右后轮
    }

}

void HAL_FDCAN_RxFifo0Callback_chassis_task(void)
{
  /*------------------------------------pid单环--------------------------------------------*/
  pid_3508_single[0].fdb = DJ_motor[0].speed_rpm;  //更新3508单环PID的反馈值
  pid_3508_single[1].fdb = DJ_motor[1].speed_rpm;  //更新3508单环PID的反馈值
  pid_3508_single[2].fdb = DJ_motor[2].speed_rpm;  //更新3508单环PID的反馈值
  pid_3508_single[3].fdb = DJ_motor[3].speed_rpm;  //更新3508单环PID的反馈值
}

