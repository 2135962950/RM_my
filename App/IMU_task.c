#include "IMU_task.h"
#include "BMI088driver.h"
#include "cmsis_os2.h"
#include "vofa.h"

/* 圆周率常量 */
#define PI  (3.14159265358979323846f)
#define HALF_PI (1.57079632679489661923f)

/* FreeRTOS 任务句柄 (定义在 Core/Src/freertos.c) */
extern osThreadId_t IMUTaskHandle;

/* 全局姿态数据实例 */
IMU_Data_t imu_data;

/* 积分误差缓存 (Mahony滤波器积分项) */
static float integral_fbx, integral_fby, integral_fbz;

/*==============================================================================
 * FreeRTOS IMU 任务
 *==============================================================================*/
void StartIMUTask(void *argument)
{
    (void)argument;
    /* 初始化 IMU (含陀螺仪零偏校准) */
    IMU_Init();

    for (;;)
    {
        /* 等待 TIM24 中断通知 (1ms 周期) */
        osThreadFlagsWait(0x01, osFlagsWaitAny, osWaitForever);

        /* 执行姿态更新 (SPI读取 + Mahony滤波 + 欧拉角转换) */
        IMU_Update();
    }
}

/*==============================================================================
 * 函数实现
 *==============================================================================*/

/*------------------------------------------------------------------------------
 * 快速平方根倒数 (Quake III 算法)
 *------------------------------------------------------------------------------*/
float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

/*------------------------------------------------------------------------------
 * Mahony AHRS 互补滤波器 (基于四元数)
 *
 * 参数:
 *   gx, gy, gz : 陀螺仪角速度 (rad/s), 已补偿零偏
 *   ax, ay, az : 加速度计 (m/s^2)
 *   dt         : 采样周期 (s)
 *
 * 参考文献: Mahony et al., "Nonlinear Complementary Filters on SO(3)"
 *------------------------------------------------------------------------------*/
void MahonyAHRSupdate(float gx, float gy, float gz,
                             float ax, float ay, float az,
                             float dt)
{
    float recip_norm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc, qd;

    /* 检查加速度计是否为零(自由落体或传感器故障) */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        /* 归一化加速度计 (转为纯方向向量) */
        recip_norm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* 从四元数估算重力方向 */
        qa = imu_data.q[0];
        qb = imu_data.q[1];
        qc = imu_data.q[2];
        qd = imu_data.q[3];

        halfvx = qb * qd - qa * qc;       /* 2*(q1*q3 - q0*q2) / 2 */
        halfvy = qa * qb + qc * qd;       /* 2*(q0*q1 + q2*q3) / 2 */
        halfvz = qa * qa - 0.5f + qd * qd; /* (q0^2 - q1^2 - q2^2 + q3^2) / 2 */
          /* 注: qa^2 + qb^2 + qc^2 + qd^2 = 1, 所以 qa^2 - qb^2 - qc^2 + qd^2 = 2*qa^2 + 2*qd^2 - 1 */

        /* 误差 = cross(估算重力, 实测重力) */
        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        /* PI 控制器: 积分误差 (用于零偏漂移补偿) */
        if (MAHONY_TWO_KI > 0.0f)
        {
            integral_fbx += MAHONY_TWO_KI * halfex * dt;
            integral_fby += MAHONY_TWO_KI * halfey * dt;
            integral_fbz += MAHONY_TWO_KI * halfez * dt;
            gx += integral_fbx;
            gy += integral_fby;
            gz += integral_fbz;
        }
        /* 比例修正陀螺仪 */
        gx += MAHONY_TWO_KP * halfex;
        gy += MAHONY_TWO_KP * halfey;
        gz += MAHONY_TWO_KP * halfez;
    }

    /* 一阶四元数积分: q(t+dt) = q(t) + 0.5 * q(t) ⊗ omega * dt */
    gx *= (0.5f * dt);
    gy *= (0.5f * dt);
    gz *= (0.5f * dt);

    qa = imu_data.q[0];
    qb = imu_data.q[1];
    qc = imu_data.q[2];
    qd = imu_data.q[3];

    imu_data.q[0] += (-qb * gx - qc * gy - qd * gz);
    imu_data.q[1] += ( qa * gx + qc * gz - qd * gy);
    imu_data.q[2] += ( qa * gy - qb * gz + qd * gx);
    imu_data.q[3] += ( qa * gz + qb * gy - qc * gx);

    /* 归一化四元数 */
    recip_norm = invSqrt(imu_data.q[0] * imu_data.q[0] +
                         imu_data.q[1] * imu_data.q[1] +
                         imu_data.q[2] * imu_data.q[2] +
                         imu_data.q[3] * imu_data.q[3]);
    imu_data.q[0] *= recip_norm;
    imu_data.q[1] *= recip_norm;
    imu_data.q[2] *= recip_norm;
    imu_data.q[3] *= recip_norm;
}

/*------------------------------------------------------------------------------
 * 快速反正弦逼近 (多项式, 最大误差 ~0.001 rad)
 *
 * asin(x) ≈ x + x^3/6 + 3x^5/40 + 5x^7/112
 * 对于 |x| 接近 1 时使用恒等式改善精度
 *------------------------------------------------------------------------------*/
float fast_asin(float x)
{
    float x_abs = (x > 0.0f) ? x : -x;
    float result;

    if (x_abs > 0.9f)
    {
        /* |x| 接近 1: 使用 asin(x) = sign(x) * (pi/2 - sqrt(2*(1-|x|)) * (1 + (1-|x|)/12)) */
        float term = 1.0f - x_abs;
        result = HALF_PI - invSqrt(1.0f / (2.0f * term)) * term * (1.0f + term * 0.083333333f);
        return (x > 0.0f) ? result : -result;
    }
    else
    {
        /* 多项式: asin(x) ≈ x * (1 + x^2 * (1/6 + x^2 * (3/40 + x^2 * 5/112))) */
        float x2 = x * x;
        result = x * (1.0f + x2 * (0.166666667f + x2 * (0.075f + x2 * 0.04464285714f)));
        return result;
    }
}

/*------------------------------------------------------------------------------
 * 快速反正切逼近
 *
 * atan(z) ≈ z * (1 - z^2/3 + z^4/5 - z^6/7), |z| <= 1
 * 对于 |z| > 1: atan(z) = sign(z) * pi/2 - atan(1/|z|)
 *------------------------------------------------------------------------------*/
float fast_atan(float z)
{
    float z_abs = (z > 0.0f) ? z : -z;

    if (z_abs > 1.0f)
    {
        float z_inv = 1.0f / z_abs;
        float z2_inv = z_inv * z_inv;
        float atan_z_inv = z_inv * (1.0f - z2_inv * (0.333333333f - z2_inv * (0.2f - z2_inv * 0.1428571429f)));
        float result = HALF_PI - atan_z_inv;
        return (z > 0.0f) ? result : -result;
    }
    else
    {
        float z2 = z * z;
        float result = z * (1.0f - z2 * (0.333333333f - z2 * (0.2f - z2 * 0.1428571429f)));
        return result;
    }
}

/*------------------------------------------------------------------------------
 * 快速 atan2 逼近
 *
 * atan2(y, x) = fast_atan(y/x) 配合象限修正
 *------------------------------------------------------------------------------*/
float fast_atan2(float y, float x)
{
    if (x > 0.0f)
    {
        return fast_atan(y / x);
    }
    else if (x < 0.0f)
    {
        if (y >= 0.0f)
            return fast_atan(y / x) + PI;
        else
            return fast_atan(y / x) - PI;
    }
    else /* x == 0 */
    {
        if (y > 0.0f)
            return HALF_PI;
        else if (y < 0.0f)
            return -HALF_PI;
        else
            return 0.0f;
    }
}

/*------------------------------------------------------------------------------
 * 四元数转欧拉角 (Z-Y-X 旋转顺序 / 航空惯例)
 *
 * 输出: imu_data.pitch, imu_data.roll, imu_data.yaw (单位: rad)
 *
 * pitch : 俯仰角, 抬头为正, 范围 [-pi/2, pi/2]
 * roll  : 横滚角, 右倾为正, 范围 [-pi, pi]
 * yaw   : 偏航角, 右转为正, 范围 [-pi, pi]
 *------------------------------------------------------------------------------*/
void QuaternionToEuler(void)
{
    float q0 = imu_data.q[0];
    float q1 = imu_data.q[1];
    float q2 = imu_data.q[2];
    float q3 = imu_data.q[3];

    /* pitch = asin(2*(q0*q2 - q1*q3)) */
    imu_data.pitch = fast_asin(2.0f * (q0 * q2 - q3 * q1));

    /* roll = atan2(2*(q0*q1 + q2*q3), 1 - 2*(q1^2 + q2^2)) */
    imu_data.roll = fast_atan2(2.0f * (q0 * q1 + q2 * q3),
                               1.0f - 2.0f * (q1 * q1 + q2 * q2));

    /* yaw = atan2(2*(q0*q3 + q1*q2), 1 - 2*(q2^2 + q3^2)) */
    imu_data.yaw = fast_atan2(2.0f * (q0 * q3 + q1 * q2),
                              1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

/*------------------------------------------------------------------------------
 * IMU 初始化: 配置BMI088 + 陀螺仪零偏校准
 *
 * 重要: 校准期间机器人必须保持静止!
 *------------------------------------------------------------------------------*/
void IMU_Init(void)
{
    uint16_t cali_cnt;

    /* 初始化 BMI088 */
    while (BMI088_init())
    {
        osDelay(10);  /* 等待传感器就绪 */
    }

    /* 清零积分项 */
    integral_fbx = 0.0f;
    integral_fby = 0.0f;
    integral_fbz = 0.0f;

    /* 初始化四元数为单位四元数 (对应零姿态) */
    imu_data.q[0] = 1.0f;
    imu_data.q[1] = 0.0f;
    imu_data.q[2] = 0.0f;
    imu_data.q[3] = 0.0f;

    /* 清零零偏 */
    imu_data.gyro_offset[0] = 0.0f;
    imu_data.gyro_offset[1] = 0.0f;
    imu_data.gyro_offset[2] = 0.0f;

    /* 陀螺仪零偏校准: 采集 GYRO_CALI_NUM 次取平均 */
    for (cali_cnt = 0; cali_cnt < GYRO_CALI_NUM; cali_cnt++)
    {
        BMI088_read(imu_data.gyro, imu_data.accel, &imu_data.temp);
        imu_data.gyro_offset[0] += imu_data.gyro[0];
        imu_data.gyro_offset[1] += imu_data.gyro[1];
        imu_data.gyro_offset[2] += imu_data.gyro[2];
        osDelay(1);
    }

    imu_data.gyro_offset[0] /= (float)GYRO_CALI_NUM;
    imu_data.gyro_offset[1] /= (float)GYRO_CALI_NUM;
    imu_data.gyro_offset[2] /= (float)GYRO_CALI_NUM;

    /* 初始化欧拉角 */
    imu_data.pitch = 0.0f;
    imu_data.roll  = 0.0f;
    imu_data.yaw   = 0.0f;
}

/*------------------------------------------------------------------------------
 * IMU 姿态更新 (在 FreeRTOS 任务上下文中运行)
 * 读取 BMI088 → 减零偏 → 加速度归一化(g单位) → Mahony滤波器 → 欧拉角转换
 *------------------------------------------------------------------------------*/
void IMU_Update(void)
{
    float dt = 1.0f / MAHONY_SAMPLE_FREQ;

    /* 读取 BMI088 传感器数据 (阻塞SPI, ~200us) */
    BMI088_read(imu_data.gyro, imu_data.accel, &imu_data.temp);

    /* 陀螺仪零偏补偿 */
    imu_data.gyro[0] -= imu_data.gyro_offset[0];
    imu_data.gyro[1] -= imu_data.gyro_offset[1];
    imu_data.gyro[2] -= imu_data.gyro_offset[2];

    /* Mahony 互补滤波 (注意: 加速度从 m/s^2 转为 g) */
    MahonyAHRSupdate(imu_data.gyro[0],
                     imu_data.gyro[1],
                     imu_data.gyro[2],
                     imu_data.accel[0] / GRAVITY,
                     imu_data.accel[1] / GRAVITY,
                     imu_data.accel[2] / GRAVITY,
                     dt);

    /* 四元数转欧拉角 */
    QuaternionToEuler();
}

/*------------------------------------------------------------------------------
 * TIM24 中断回调 (1ms 周期, ISR 上下文)
 *
 * 只做轻量操作: 计数 + 发任务通知
 * 实际 IMU 读取和姿态计算在任务上下文中完成
 *------------------------------------------------------------------------------*/
void HAL_TIM24_Callback_IMU_task(void)
{
    static uint16_t count = 0;
    static uint16_t count_1 = 0;

    count++;
    count_1++;
    if (count >= 1)  /* 每1ms 通知一次 */
    {
        count = 0;
        osThreadFlagsSet(IMUTaskHandle, 0x01);
    }
    if (count_1 >= 10)  /* 每10ms 通知一次 */
    {
        count_1 = 0;
    }
}

