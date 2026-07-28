#ifndef __CAN_RT_H
#define __CAN_RT_H

#include "bsp_can.h"


/*---------------------------------------can ID 设置------------------------------------------------------------------*/
/* CAN send and receive ID */
typedef enum
{
    DJ_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,

    CAN_YAW_MOTOR_ID = 0x205,
    CAN_PIT_MOTOR_ID = 0x206,
    CAN_TRIGGER_MOTOR_ID = 0x207,
    DJ_GIMBAL_ALL_ID = 0x1FE,

} DJ_can_id_e;

/* 达秒控制模式枚举 */
typedef enum {
    DM_MODE_MIT   = 0x000,      //MIT模式
    DM_MODE_POS   = 0x100,      //位置速度模式
    DM_MODE_SPD   = 0x200       //速度模式
} DM_control_mode_e;

/* 达秒电机 CAN ID 枚举（从站 ID） */
typedef enum {
    DM_CAN_ID_M1 = 0x01,
    DM_CAN_ID_M2 = 0x02,
    DM_CAN_ID_M3 = 0x03,
    DM_CAN_ID_M4 = 0x04
} DM_can_id_e;

/* 达秒MasterID 枚举 */
//CAN接收ID
typedef enum {
    DM_MASTER_ID_M1 = 0x201,
    DM_MASTER_ID_M2 = 0x202,
    DM_MASTER_ID_M3 = 0x203,
    DM_MASTER_ID_M4 = 0x204
} DM_master_id_e;

/*---------------------------------------can ID 设置------------------------------------------------------------------*/

/*------------------------------------------DM电机MIT模式---------------------------------------------------------*/

//MIT模式物理量范围（请根据你的实际调试助手设置修改）
#define P_des_MAX  3.14f   //位置给定范围
#define V_des_MAX  20.0f   //速度给定范围
#define KP_MAX 500.0f       //位置比例系数范围
#define KD_MAX 5.0f         //位置微分系数范围
#define T_ff_MAX 1.0f  //转矩给定值范围

//DM MIT模式控制帧
typedef struct 
{
    int16_t p_des;
    int16_t v_des; 
    uint16_t kp; 
    uint16_t kd; 
    int16_t t_ff;

}MIT_control_frame;

/* ------------------------------------------------DM电机MIT模式--------------------------------------------------*/


/*--------------------------------接收电机反馈数据数据结构体--------------------*/

//达秒电机 反馈 值映射范围
#define POS_MAX 3.14f             //位置范围
#define VEL_MAX 20.0f             //速度范围
#define TOR_MAX 1.0f             //扭矩范围

//DJ motor data
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
} DJ_motor_measure_t;

//DM motor data
typedef struct
{
    uint8_t ID;         //id号
    uint8_t ERR;        //错误类型
    float POS;        //位置信息
    float VEL;        //速度信息
	float TOR; 	    //扭矩信息
	uint8_t T_MOS;      //驱动上MOS的平均温度 /摄氏度
	uint8_t	T_Rotor;    //电机内部线圈的平均温度 /摄氏度

} DM_motor_measure_t;

extern DJ_motor_measure_t DJ_motor[9]; //DJ电机
extern DM_motor_measure_t DM_motor[4]; //DM-J4310电机

/*-------------------------------------接收电机数据数据结构体--------------------------------*/

/**-----------------------------------------------------------------函数声明----------------------------------------------------------------------------*/
int float_to_uint(float x_float, float x_min, float x_max, int bits);   
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_sint(float x_float, float x_min, float x_max, int bits);
float sint_to_float(int x_int, float x_min, float x_max, int bits);

/*---------------------------------------------达秒电机控制-----------------------------------------------------*/
void DM_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame ,DM_control_mode_e mode , DM_can_id_e id);  //使能达秒电机
void DM_Motor_Disable(FDCAN_TxFrame_TypeDef *TxFrame ,DM_control_mode_e mode , DM_can_id_e id);  //失能达秒电机
void DM_Motor_speed_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float target_speed ); //达秒电机速度控制
void DM_Motor_MIT_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float pos, float vel,float kp, float kd, float tor);    //达秒电机MIT控制
void DM_Motor_POS_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float P_des , float V_des); //达秒电机位置速度控制


/*--------------------------------------------大疆电机控制------------------------------------------------*/
// void DJ_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame ,DJ_can_id_e id ,int16_t DJ_motor_speed[4]); //数组型
void DJ_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame ,DJ_can_id_e id ,int16_t motor0,int16_t motor1,int16_t motor2,int16_t motor3); //单个型
void CAN_cmd_chassis_reset_ID(FDCAN_TxFrame_TypeDef *TxFrame);  //快速设置3508电机(C620电调)ID

/*--------------------------------FDCAN中断回调函数can_RT版(已经在bsp_IT.c中调用)------------------------------------------------*/
void HAL_FDCAN_RxFifo0Callback_can_RT(FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifo0ITs);

/**-------------------------------------------------------------------函数声明-----------------------------------------------------------------------------------*/



#endif

