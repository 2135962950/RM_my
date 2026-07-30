/**
 * @file    IMU_task.c
 * @brief   IMU 姿态解算 — Mahony 互补滤波 + 静止检测在线零偏估计
 *
 * 算法:
 *   1. 陀螺仪 1阶 IIR 低通滤波 (80Hz)
 *   2. Mahony 互补滤波: 加速度计校正 pitch/roll
 *   3. 静止检测: 陀螺仪方差 EMA + 持续确认
 *   4. 在线零偏估计: 静止时 bias += gain * gyro_comp (简单稳定)
 *
 * 硬件: STM32H7 (Cortex-M7), BMI088
 * 周期: 1000Hz (1ms)
 */

#include "IMU_task.h"
#include "BMI088driver.h"
#include "cmsis_os2.h"
#include "stm32h7xx_hal.h"
#include <string.h>

/* 圆周率常量 */
#define PI      (3.14159265358979323846f)
#define HALF_PI (1.57079632679489661923f)

/*==============================================================================
 * Flash 校准存储
 *
 * 首次启动校准 3 秒并存入 Flash, 之后启动直接加载 (0 秒)
 * 格式: magic(4B) + offset[3](12B) + crc(4B) = 20B → 填充到 32B FlashWord
 *==============================================================================*/
typedef struct {
    uint32_t magic;
    float    gyro_offset[3];
    uint32_t crc;
} calib_data_t;

static calib_data_t calib_buf __attribute__((aligned(32)));

static uint32_t Calib_CRC32(const uint8_t *data, int len)
{
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
    }
    return ~crc;
}

/* 从 Flash 加载, 返回 1=成功 */
static int Calib_Load(float offset[3])
{
    const calib_data_t *p = (const calib_data_t *)CALIB_FLASH_ADDR;
    if (p->magic != CALIB_MAGIC) return 0;
    uint32_t crc = Calib_CRC32((const uint8_t *)p->gyro_offset, 12);
    if (crc != p->crc) return 0;
    offset[0] = p->gyro_offset[0];
    offset[1] = p->gyro_offset[1];
    offset[2] = p->gyro_offset[2];
    return 1;
}

/* 写入 Flash, 返回 1=成功 */
static int Calib_Save(const float offset[3])
{
    calib_buf.magic = CALIB_MAGIC;
    calib_buf.gyro_offset[0] = offset[0];
    calib_buf.gyro_offset[1] = offset[1];
    calib_buf.gyro_offset[2] = offset[2];
    calib_buf.crc = Calib_CRC32((const uint8_t *)calib_buf.gyro_offset, 12);

    HAL_FLASH_Unlock();

    FLASH_EraseInitTypeDef erase = {
        .TypeErase = FLASH_TYPEERASE_SECTORS,
        .Banks     = FLASH_BANK_1,
        .Sector    = CALIB_FLASH_SECTOR,
        .NbSectors = 1,
    };
    uint32_t err;
    if (HAL_FLASHEx_Erase(&erase, &err) != HAL_OK) {
        HAL_FLASH_Lock();
        return 0;
    }

    uint32_t *src = (uint32_t *)&calib_buf;
    for (int i = 0; i < 8; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                              CALIB_FLASH_ADDR + i * 4,
                              (uint32_t)(src + i)) != HAL_OK) {
            HAL_FLASH_Lock();
            return 0;
        }
    }

    HAL_FLASH_Lock();
    return 1;
}

/* FreeRTOS 任务句柄 */
extern osThreadId_t IMUTaskHandle;

/* 全局姿态数据 */
IMU_Data_t imu_data;
volatile uint8_t IMU_init_OK = 0;
/*==============================================================================
 * 模块私有静态变量
 *==============================================================================*/
static float gyro_lpf_state[3];  /* 陀螺仪低通滤波延迟单元 */
static float gyro_ema[3];        /* 静止检测: 陀螺仪 EMA 均值 */
static float gyro_sq_ema[3];     /* 静止检测: 陀螺仪平方 EMA 均值 */
static int   gyro_ema_ready;     /* EMA 初始化标志 */
static int   stationary_cnt;     /* 静止连续计数 */
static int   stationary_flag;    /* 当前静止状态 (1=静止, 0=运动) */

/*==============================================================================
 * 前向声明
 *==============================================================================*/
static void MahonyAHRSupdate(float gx, float gy, float gz,
                             float ax, float ay, float az, float dt);
static void apply_gyro_lpf(const float raw[3], float filtered[3]);
static int  detect_stationary(const float gyro[3]);

/*==============================================================================
 * FreeRTOS IMU 任务
 *==============================================================================*/
void StartIMUTask(void *argument)
{
    (void)argument;
    IMU_Init();
    IMU_init_OK = 1; //IMU初始化完成
    for (;;)
    {
        osThreadFlagsWait(0x01, osFlagsWaitAny, osWaitForever);
        IMU_Update();
    }
}

/*==============================================================================
 * Mahony AHRS 互补滤波器 (比例项, 无积分)
 *
 * 加速度计校正 pitch/roll, 不校正 yaw (需要磁力计或静止检测)
 *
 * 参数:
 *   gx,gy,gz : 陀螺仪角速度 (rad/s), 已补偿零偏
 *   ax,ay,az : 加速度计 (g 单位, 已归一化)
 *   dt       : 采样周期 (s)
 *==============================================================================*/
static void MahonyAHRSupdate(float gx, float gy, float gz,
                             float ax, float ay, float az, float dt)
{
    float recip_norm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc, qd;

    /* 检查加速度计有效性 (非自由落体) */
    if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        /* 归一化加速度计 */
        recip_norm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recip_norm;
        ay *= recip_norm;
        az *= recip_norm;

        /* 从四元数估算重力方向 */
        qa = imu_data.q[0];
        qb = imu_data.q[1];
        qc = imu_data.q[2];
        qd = imu_data.q[3];

        halfvx = qb * qd - qa * qc;
        halfvy = qa * qb + qc * qd;
        halfvz = qa * qa - 0.5f + qd * qd;

        /* 误差 = cross(估算重力, 实测加速度) */
        halfex = (ay * halfvz - az * halfvy);
        halfey = (az * halfvx - ax * halfvz);
        halfez = (ax * halfvy - ay * halfvx);

        /* 比例修正陀螺仪 (仅此一项, 无积分) */
        gx += MAHONY_KP * halfex;
        gy += MAHONY_KP * halfey;
        gz += MAHONY_KP * halfez;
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

/*==============================================================================
 * 1阶 IIR 低通滤波器 (陀螺仪)
 *
 * y[n] = α·x[n] + (1-α)·y[n-1],  fc ≈ 80Hz @ 1kHz
 *==============================================================================*/
static void apply_gyro_lpf(const float raw[3], float filtered[3])
{
    float a = GYRO_LPF_ALPHA;
    filtered[0] = a * raw[0] + (1.0f - a) * gyro_lpf_state[0];
    filtered[1] = a * raw[1] + (1.0f - a) * gyro_lpf_state[1];
    filtered[2] = a * raw[2] + (1.0f - a) * gyro_lpf_state[2];

    gyro_lpf_state[0] = filtered[0];
    gyro_lpf_state[1] = filtered[1];
    gyro_lpf_state[2] = filtered[2];
}

/*==============================================================================
 * 静止检测 — 陀螺仪方差 EMA 估计
 *
 * 返回: 1 = 静止 (ZAVU 可触发), 0 = 运动中
 *==============================================================================*/
static int detect_stationary(const float gyro[3])
{
    int i;
    float a = STATIONARY_EMA_ALPHA;

    /* 首次调用时初始化 EMA */
    if (!gyro_ema_ready)
    {
        for (i = 0; i < 3; i++)
        {
            gyro_ema[i]    = gyro[i];
            gyro_sq_ema[i] = gyro[i] * gyro[i];
        }
        gyro_ema_ready = 1;
        stationary_cnt = 0;
        stationary_flag = 0;
        return 0;
    }

    int all_below = 1;
    for (i = 0; i < 3; i++)
    {
        gyro_ema[i]    = a * gyro[i] + (1.0f - a) * gyro_ema[i];
        gyro_sq_ema[i] = a * gyro[i] * gyro[i]
                       + (1.0f - a) * gyro_sq_ema[i];

        float var = gyro_sq_ema[i] - gyro_ema[i] * gyro_ema[i];
        if (var < 0.0f) var = 0.0f;

        if (var >= STATIONARY_VAR_THRESH)
        {
            all_below = 0;
        }
    }

    if (all_below)
    {
        stationary_cnt++;
        if (stationary_cnt >= STATIONARY_CONFIRM_CNT)
        {
            stationary_cnt = STATIONARY_CONFIRM_CNT;
            stationary_flag = 1;
            return 1;
        }
    }
    else
    {
        stationary_cnt = 0;
        stationary_flag = 0;
    }

    return 0;
}

/*==============================================================================
 * IMU 初始化: BMI088 配置 + 陀螺仪零偏校准
 *
 * 重要: 校准期间机器人必须保持完全静止!
 *==============================================================================*/
void IMU_Init(void)
{
    uint16_t cali_cnt;

    /* 初始化 BMI088 */
    while (BMI088_init())
    {
        osDelay(10);
    }

    /* 初始化四元数为单位四元数 */
    imu_data.q[0] = 1.0f;
    imu_data.q[1] = 0.0f;
    imu_data.q[2] = 0.0f;
    imu_data.q[3] = 0.0f;

    imu_data.pitch = 0.0f;
    imu_data.roll  = 0.0f;
    imu_data.yaw   = 0.0f;

    /* 初始化 LPF 状态 (首帧原始数据) */
    float first_gyro[3];
    BMI088_read(first_gyro, imu_data.accel, &imu_data.temp);
    gyro_lpf_state[0] = first_gyro[0];
    gyro_lpf_state[1] = first_gyro[1];
    gyro_lpf_state[2] = first_gyro[2];

    /*------------------------------------------------------------------
     * 陀螺仪零偏: 优先从 Flash 加载, 无效则重新校准并存入 Flash
     *------------------------------------------------------------------*/
    if (Calib_Load(imu_data.gyro_offset))
    {
        /* Flash 中有有效校准数据, 直接使用 (0 秒等待) */
    }
    else
    {
        /* 首次启动或数据无效: 执行校准 (需保持静止) */
        imu_data.gyro_offset[0] = 0.0f;
        imu_data.gyro_offset[1] = 0.0f;
        imu_data.gyro_offset[2] = 0.0f;

        for (cali_cnt = 0; cali_cnt < GYRO_CALI_NUM; cali_cnt++)
        {
            float raw_gyro[3], filtered_gyro[3];
            BMI088_read(raw_gyro, imu_data.accel, &imu_data.temp);
            apply_gyro_lpf(raw_gyro, filtered_gyro);
            imu_data.gyro_offset[0] += filtered_gyro[0];
            imu_data.gyro_offset[1] += filtered_gyro[1];
            imu_data.gyro_offset[2] += filtered_gyro[2];
            osDelay(1);
        }

        imu_data.gyro_offset[0] /= (float)GYRO_CALI_NUM;
        imu_data.gyro_offset[1] /= (float)GYRO_CALI_NUM;
        imu_data.gyro_offset[2] /= (float)GYRO_CALI_NUM;

        /* 存入 Flash, 下次启动直接复用 */
        Calib_Save(imu_data.gyro_offset);
    }

    /* 初始在线零偏 = 校准值 */
    imu_data.bias_est[0] = imu_data.gyro_offset[0];
    imu_data.bias_est[1] = imu_data.gyro_offset[1];
    imu_data.bias_est[2] = imu_data.gyro_offset[2];

    /* 初始化陀螺仪输出 */
    imu_data.gyro[0] = 0.0f;
    imu_data.gyro[1] = 0.0f;
    imu_data.gyro[2] = 0.0f;

    /* 静止检测将在首次 IMU_Update 时自动初始化 */
    gyro_ema_ready = 0;
    stationary_cnt = 0;
    stationary_flag = 0;
}

/*==============================================================================
 * 强制重新校准 (用户可在需要时调用, 如温度剧变后)
 *
 * 重新执行 3 秒校准并更新 Flash, 校准期间机器人必须静止
 *==============================================================================*/
void IMU_ForceRecalibrate(void)
{
    uint16_t cali_cnt;

    imu_data.gyro_offset[0] = 0.0f;
    imu_data.gyro_offset[1] = 0.0f;
    imu_data.gyro_offset[2] = 0.0f;

    for (cali_cnt = 0; cali_cnt < GYRO_CALI_NUM; cali_cnt++)
    {
        float raw_gyro[3], filtered_gyro[3];
        BMI088_read(raw_gyro, imu_data.accel, &imu_data.temp);
        apply_gyro_lpf(raw_gyro, filtered_gyro);
        imu_data.gyro_offset[0] += filtered_gyro[0];
        imu_data.gyro_offset[1] += filtered_gyro[1];
        imu_data.gyro_offset[2] += filtered_gyro[2];
        osDelay(1);
    }

    imu_data.gyro_offset[0] /= (float)GYRO_CALI_NUM;
    imu_data.gyro_offset[1] /= (float)GYRO_CALI_NUM;
    imu_data.gyro_offset[2] /= (float)GYRO_CALI_NUM;

    imu_data.bias_est[0] = imu_data.gyro_offset[0];
    imu_data.bias_est[1] = imu_data.gyro_offset[1];
    imu_data.bias_est[2] = imu_data.gyro_offset[2];

    Calib_Save(imu_data.gyro_offset);
}

/*==============================================================================
 * IMU 姿态更新 (1000Hz)
 *
 * 流程: BMI088_read → LPF → 零偏补偿 → Mahony → 静止检测+零偏更新 → 欧拉角
 *==============================================================================*/
void IMU_Update(void)
{
    float dt = 1.0f / IMU_SAMPLE_FREQ;
    float raw_gyro[3], filtered_gyro[3];

    /*------------------------------------------------------------------
     * 1. 读取传感器
     *------------------------------------------------------------------*/
    BMI088_read(raw_gyro, imu_data.accel, &imu_data.temp);

    /*------------------------------------------------------------------
     * 2. 陀螺仪低通滤波
     *------------------------------------------------------------------*/
    apply_gyro_lpf(raw_gyro, filtered_gyro);

    /*------------------------------------------------------------------
     * 3. 零偏补偿
     *------------------------------------------------------------------*/
    imu_data.gyro[0] = filtered_gyro[0] - imu_data.bias_est[0];
    imu_data.gyro[1] = filtered_gyro[1] - imu_data.bias_est[1];
    imu_data.gyro[2] = filtered_gyro[2] - imu_data.bias_est[2];

    /*------------------------------------------------------------------
     * 4. Mahony 互补滤波 (加速度计校正 pitch/roll)
     *------------------------------------------------------------------*/
    MahonyAHRSupdate(imu_data.gyro[0],
                     imu_data.gyro[1],
                     imu_data.gyro[2],
                     imu_data.accel[0] / GRAVITY,
                     imu_data.accel[1] / GRAVITY,
                     imu_data.accel[2] / GRAVITY,
                     dt);

    /*------------------------------------------------------------------
     * 5. 静止检测 + 在线零偏估计
     *
     *    静止时: bias_est += gain * gyro_comp
     *    简单 EMA, 时间常数 = 1/gain 秒, 稳定不发散
     *------------------------------------------------------------------*/
    if (detect_stationary(imu_data.gyro))
    {
        float gain = STATIONARY_BIAS_GAIN * dt;
        imu_data.bias_est[0] += gain * imu_data.gyro[0];
        imu_data.bias_est[1] += gain * imu_data.gyro[1];
        imu_data.bias_est[2] += gain * imu_data.gyro[2];
    }

    /*------------------------------------------------------------------
     * 6. 四元数 → 欧拉角
     *------------------------------------------------------------------*/
    QuaternionToEuler();
}

/*==============================================================================
 * 四元数转欧拉角 (Z-Y-X 旋转顺序 / 航空惯例)
 *
 * pitch : 俯仰角, 抬头为正, 范围 [-π/2, π/2]
 * roll  : 横滚角, 右倾为正, 范围 [-π, π]
 * yaw   : 偏航角, 右转为正, 范围 [-π, π]
 *==============================================================================*/
void QuaternionToEuler(void)
{
    float q0 = imu_data.q[0];
    float q1 = imu_data.q[1];
    float q2 = imu_data.q[2];
    float q3 = imu_data.q[3];

    imu_data.pitch = fast_asin(2.0f * (q0 * q2 - q3 * q1));

    imu_data.roll = fast_atan2(2.0f * (q0 * q1 + q2 * q3),
                               1.0f - 2.0f * (q1 * q1 + q2 * q2));

    imu_data.yaw = fast_atan2(2.0f * (q0 * q3 + q1 * q2),
                              1.0f - 2.0f * (q2 * q2 + q3 * q3));
}

/*==============================================================================
 * 快速数学函数
 *==============================================================================*/

/* 快速平方根倒数 (Quake III) */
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

/* 快速反正弦 (多项式逼近, 误差 ~0.001 rad) */
float fast_asin(float x)
{
    float x_abs = (x > 0.0f) ? x : -x;

    if (x_abs > 0.9f)
    {
        float term = 1.0f - x_abs;
        float result = HALF_PI - invSqrt(1.0f / (2.0f * term))
                       * term * (1.0f + term * 0.083333333f);
        return (x > 0.0f) ? result : -result;
    }
    else
    {
        float x2 = x * x;
        return x * (1.0f + x2 * (0.166666667f
                    + x2 * (0.075f + x2 * 0.04464285714f)));
    }
}

/* 快速反正切 (多项式逼近) */
float fast_atan(float z)
{
    float z_abs = (z > 0.0f) ? z : -z;

    if (z_abs > 1.0f)
    {
        float z_inv = 1.0f / z_abs;
        float z2_inv = z_inv * z_inv;
        float result = HALF_PI - z_inv * (1.0f - z2_inv
                       * (0.333333333f - z2_inv
                       * (0.2f - z2_inv * 0.1428571429f)));
        return (z > 0.0f) ? result : -result;
    }
    else
    {
        float z2 = z * z;
        return z * (1.0f - z2 * (0.333333333f
                    - z2 * (0.2f - z2 * 0.1428571429f)));
    }
}

/* 快速 atan2 */
float fast_atan2(float y, float x)
{
    if (x > 0.0f)
        return fast_atan(y / x);
    else if (x < 0.0f)
        return (y >= 0.0f) ? fast_atan(y / x) + PI
                           : fast_atan(y / x) - PI;
    else
        return (y > 0.0f) ? HALF_PI : (y < 0.0f) ? -HALF_PI : 0.0f;
}

/*==============================================================================
 * TIM24 中断回调 (1ms, ISR 上下文)
 *==============================================================================*/
void HAL_TIM24_Callback_IMU_task(void)
{
    static uint16_t count = 0;
    static uint16_t count_1 = 0;

    count++;
    count_1++;
    if (count >= 1)
    {
        count = 0;
        osThreadFlagsSet(IMUTaskHandle, 0x01);
    }
    if (count_1 >= 10)
    {
        count_1 = 0;
    }
}
