#ifndef __GLOBAL_TASK_H
#define __GLOBAL_TASK_H

#include "main.h"

/*==============================================================================
 * Yaw 绝对角度控制 — 常量
 *
 * ENC_PER_REV        : 电机转一圈的编码器 ticks 数 (8192)
 * MAX_YAW_RATE_TICK  : 摇杆推到底时的 yaw 角速度 (ticks/s), 4096 = 半圈/秒
 * YAW_LOOP_DT        : 遥控器灵敏度
 *==============================================================================*/
#define PI_F              (3.14159265358979323846f)
#define TWO_PI_F          (6.28318530717958647692f)
#define ENC_PER_REV       (8192.0f)
#define MAX_YAW_RATE_TICK (4096.0f)
#define YAW_LOOP_DT       (0.01f)

/*==============================================================================
 * 云台状态结构体
 *
 * target_yaw_ticks   : 目标 yaw 位置 (ticks, 连续无界)
 * continuous_yaw_rad : IMU yaw 解缠绕后的连续角度 (rad, 连续无界)
 * last_imu_yaw       : 上一帧 IMU yaw (rad), 用于跳变检测
 * init_flag          : 解缠绕首次初始化标志
 * sync_flag          : 退出保护模式后需同步 target 到当前位置
 *==============================================================================*/
typedef struct
{
    float    target_yaw_ticks;
    float    continuous_yaw_rad;
    float    last_imu_yaw;
    uint8_t  init_flag;
    uint8_t  sync_flag;

} GimbalState_t;

extern GimbalState_t gimbal_state;

void HAL_TIM24_Callback_global_task(void);
void HAL_FDCAN_RxFifo0Callback_global_task(void);


#endif
