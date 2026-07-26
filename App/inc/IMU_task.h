#ifndef __IMU_TASK_H
#define __IMU_TASK_H

#include "stdint.h"

/* Mahony 滤波器参数 */
#define MAHONY_TWO_KP   (2.0f)      /* 比例增益 * 2 */
#define MAHONY_TWO_KI   (0.0f)      /* 积分增益 * 2 (0=不使用积分) */
#define MAHONY_SAMPLE_FREQ   (1000.0f)  /* 采样频率 Hz (1ms) */
#define GYRO_CALI_NUM    (1000)     /* 陀螺仪零偏校准采样次数 */
#define GRAVITY          (9.81f)    /* 重力加速度 m/s^2 */

/* 姿态数据结构体 */
typedef struct
{
    float q[4];           /* 四元数: q0(标量), q1, q2, q3 */
    float pitch;          /* 俯仰角 (rad) */
    float roll;           /* 横滚角 (rad) */
    float yaw;            /* 偏航角 (rad) */
    float gyro[3];        /* 陀螺仪数据, 已补偿零偏 (rad/s) */
    float accel[3];       /* 加速度计数据 (m/s^2) */
    float temp;           /* 温度 (℃) */
    float gyro_offset[3]; /* 陀螺仪零偏 (rad/s) */
} IMU_Data_t;

/* 全局姿态数据 */
extern IMU_Data_t imu_data;

/* 函数声明 */
void IMU_Init(void);
void HAL_TIM24_Callback_IMU_task(void);
void IMU_Update(void);
void MahonyAHRSupdate(float gx, float gy, float gz,
                      float ax, float ay, float az, float dt);
void QuaternionToEuler(void);
float invSqrt(float x);
float fast_asin(float x);
float fast_atan(float z);
float fast_atan2(float y, float x);

#endif
