#ifndef __IMU_TASK_H
#define __IMU_TASK_H

#include "stdint.h"

/*==============================================================================
 * 采样与校准参数
 *==============================================================================*/
#define IMU_SAMPLE_FREQ        (1000.0f)   /* 采样频率 Hz */
#define GYRO_CALI_DURATION_S   (3)         /* 校准时长 (秒), 仅首次或强制时执行 */
#define GYRO_CALI_NUM          (GYRO_CALI_DURATION_S * 1000)  /* 校准采样次数 */
#define GRAVITY                (9.81f)     /* 重力加速度 m/s^2 */

/*==============================================================================
 * Flash 校准存储 (STM32H723 最后扇区 0x080E0000)
 *==============================================================================*/
#define CALIB_FLASH_ADDR       0x080E0000
#define CALIB_FLASH_SECTOR     FLASH_SECTOR_7
#define CALIB_MAGIC            0x494D5543  /* "IMUC" */

/*==============================================================================
 * 陀螺仪低通滤波器 (1阶 IIR, fc≈80Hz @ 1kHz)
 *==============================================================================*/
#define GYRO_LPF_ALPHA         (0.334f)

/*==============================================================================
 * Mahony 互补滤波器参数
 *
 * KP: 比例增益 — 加速度计校正强度 (越大越快, 但噪声越大)
 *     推荐范围 0.5~2.0, 默认 1.0
 *==============================================================================*/
#define MAHONY_KP              (1.0f)

/*==============================================================================
 * 静止检测 + 在线零偏估计参数
 *
 * 检测: EMA 估计陀螺仪方差, 三轴方差 < 阈值且持续确认 → 判定静止
 * 更新: bias_est += GAIN * gyro_comp  (简单 EMA, 不会发散)
 *
 * STATIONARY_BIAS_GAIN: 零偏更新速率 (rad/s per rad/s of residual)
 *   0.5 = 时间常数 ~2s, 0.2 = ~5s, 1.0 = ~1s
 *==============================================================================*/
#define STATIONARY_VAR_THRESH  (2.0e-4f)   /* 方差阈值 (rad/s)^2 */
#define STATIONARY_CONFIRM_CNT (80)        /* 确认计数 (80ms) */
#define STATIONARY_EMA_ALPHA   (0.02f)     /* EMA 系数 (~50样本窗口) */
#define STATIONARY_BIAS_GAIN   (0.5f)      /* 零偏更新增益 */

/*==============================================================================
 * 姿态数据结构体
 *==============================================================================*/
typedef struct
{
    float q[4];           /* 四元数: q0(标量), q1, q2, q3 */
    float pitch;          /* 俯仰角 (rad), 抬头为正 */
    float roll;           /* 横滚角 (rad), 右倾为正 */
    float yaw;            /* 偏航角 (rad), 右转为正 */
    float gyro[3];        /* 陀螺仪角速度 (rad/s), 已补偿零偏 */
    float accel[3];       /* 加速度计数据 (m/s^2) */
    float temp;           /* 温度 (℃) */
    float gyro_offset[3]; /* 陀螺仪启动零偏 (rad/s), 初始校准值 (不变) */
    float bias_est[3];    /* 在线零偏估计 (rad/s), 静止时动态更新 */
} IMU_Data_t;

//IMU初始化完成标志
extern volatile uint8_t IMU_init_OK;

/* 全局姿态数据 */ 
extern IMU_Data_t imu_data;

/*==============================================================================
 * 函数声明
 *==============================================================================*/
void IMU_Init(void);
void IMU_ForceRecalibrate(void);
void HAL_TIM24_Callback_IMU_task(void);
void IMU_Update(void);
void QuaternionToEuler(void);
float invSqrt(float x);
float fast_asin(float x);
float fast_atan(float z);
float fast_atan2(float y, float x);

#endif
