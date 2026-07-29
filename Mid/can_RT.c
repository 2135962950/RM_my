#include "can_RT.h"
#include <fdcan.h>

DJ_motor_measure_t DJ_motor[9]; //DJ电机反馈数据(已解析)
DM_motor_measure_t DM_motor[4]; //DM-J4310电机反馈数据(已解析)

/*--------------------------------------------------CAN数据反馈----------------------------------------------------------------*/
//DJ电机反馈帧解析
#define get_DJ_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (int16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (int16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
	
//DM-J4310电机反馈帧解析(映射版)
#define get_DM_motor_measure(ptr, data)\
    {\
        int pos;\
        int vel;\
        int tor;\
	    (ptr)->ID = (data[0])&0x0F;\
	    (ptr)->ERR = (data[0])>>4;\
	    pos = (data[1]<<8)|data[2];\
	    vel = (data[3]<<4)|(data[4]>>4);\
	    tor = ((data[4]&0xF)<<8)|data[5];\
	    (ptr)->POS = uint_to_float(pos, -POS_MAX, POS_MAX, 16);\
	    (ptr)->VEL = uint_to_float(vel, -VEL_MAX, VEL_MAX, 12);\
	    (ptr)->TOR = uint_to_float(tor, -TOR_MAX, TOR_MAX, 12);\
	    (ptr)->T_MOS = (float)(data[6]);\
	    (ptr)->T_Rotor = (float)(data[7]);\
    }

//接收反馈数据
void HAL_FDCAN_RxFifo0Callback_can_RT(FDCAN_HandleTypeDef *hfdcan, uint32_t Rxfifo0ITs)
{
    UNUSED(Rxfifo0ITs);//未使用标记
    FDCAN_RxHeaderTypeDef fdcan_rx_header; 
    static uint8_t fdcan_rx_data[8];

    HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &fdcan_rx_header, fdcan_rx_data);
    if (hfdcan == &hfdcan1)
    {
        //DJ电机反馈帧解析(发射机构)
        switch (fdcan_rx_header.Identifier)
	    {
 		    case 0x201: 
                get_DJ_motor_measure(&DJ_motor[6], fdcan_rx_data);
                break;
 		    case 0x202: 
                get_DJ_motor_measure(&DJ_motor[7], fdcan_rx_data);
                break;
 		    case 0x203: 
                get_DJ_motor_measure(&DJ_motor[8], fdcan_rx_data);
                break;
            default:
                break;          
	    }
    }   
    else if(hfdcan == &hfdcan2)
    {
        switch (fdcan_rx_header.Identifier)
	    {
 		    case 0x201: 
                get_DJ_motor_measure(&DJ_motor[0], fdcan_rx_data);
                break;
 		    case 0x202: 
                get_DJ_motor_measure(&DJ_motor[1], fdcan_rx_data);
                break;
 		    case 0x203: 
                get_DJ_motor_measure(&DJ_motor[2], fdcan_rx_data);
                break;
 		    case 0x204: 
                get_DJ_motor_measure(&DJ_motor[3], fdcan_rx_data);
                break;
            default:
                break;          
	    }

    }
    else if(hfdcan == &hfdcan3)
    {
        switch (fdcan_rx_header.Identifier)
	    {
 		    case 0x205: 
                get_DJ_motor_measure(&DJ_motor[4], fdcan_rx_data);
                break;
 		    case 0x206: 
                get_DJ_motor_measure(&DJ_motor[5], fdcan_rx_data);
                break;
            default:
                break;          
	    }
    }


}
/*--------------------------------------------------CAN数据反馈----------------------------------------------------------------*/

/*-------------------------------------------------达秒电机--------------------------------------------------------------------*/
//使能达秒电机
void DM_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame ,DM_control_mode_e mode ,DM_can_id_e id)
{
    TxFrame->Header.Identifier = mode + id;
    TxFrame->Header.DataLength = 8;

    TxFrame->Data[0] = 0xFF;
    TxFrame->Data[1] = 0xFF;
    TxFrame->Data[2] = 0xFF;
    TxFrame->Data[3] = 0xFF;
    TxFrame->Data[4] = 0xFF;
    TxFrame->Data[5] = 0xFF;
    TxFrame->Data[6] = 0xFF;
    TxFrame->Data[7] = 0xFC;

    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header,TxFrame->Data);
    
}

//失能达秒电机
void DM_Motor_Disable(FDCAN_TxFrame_TypeDef *TxFrame ,DM_control_mode_e mode ,DM_can_id_e id)
{
    TxFrame->Header.Identifier = mode + id;
    TxFrame->Header.DataLength = 8;

    TxFrame->Data[0] = 0xFF;
    TxFrame->Data[1] = 0xFF;
    TxFrame->Data[2] = 0xFF;
    TxFrame->Data[3] = 0xFF;
    TxFrame->Data[4] = 0xFF;
    TxFrame->Data[5] = 0xFF;
    TxFrame->Data[6] = 0xFF;
    TxFrame->Data[7] = 0xFD;

    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header,TxFrame->Data);
    
}


//达秒电机速度模式控制
void DM_Motor_speed_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float target_speed )
{
	uint8_t *vbuf;
	uint8_t data[4];
	vbuf=(uint8_t*)&target_speed;
	
    TxFrame->Header.Identifier = id + DM_MODE_SPD;
    TxFrame->Header.DataLength = 4;

	data[0] = *vbuf;
    data[1] = *(vbuf+1);
    data[2] = *(vbuf+2);
    data[3] = *(vbuf+3);
	
    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, data);
}

/**
************************************************************************
* @brief:      	DM_Motor_MIT_control: MIT模式下的电机控制函数
* @param[in]:   TxFrame:		指向FDCAN_TxFrame_TypeDef结构的指针,用于设置fdcan发送参数
* @param[in]:   id:         	电机ID，指定目标电机
* @param[in]:   pos:			位置给定值
* @param[in]:   vel:			速度给定值
* @param[in]:   kp:				位置比例系数
* @param[in]:   kd:				位置微分系数
* @param[in]:   torq:			转矩给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送MIT模式下的控制帧。
************************************************************************
**/
void DM_Motor_MIT_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float pos, float vel,float kp, float kd, float tor)
{
	uint8_t data[8];
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    TxFrame->Header.Identifier = id + DM_MODE_MIT;
    TxFrame->Header.DataLength = 8;

	pos_tmp = float_to_uint(pos, -P_des_MAX, P_des_MAX, 16);
	vel_tmp = float_to_uint(vel, -V_des_MAX, V_des_MAX, 12);
	tor_tmp = float_to_uint(tor, -T_ff_MAX, T_ff_MAX, 12);
	kp_tmp  = float_to_uint(kp,  0, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  0, KD_MAX, 12);

	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;
	
    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, data);
}
//达秒电机位置控制
void DM_Motor_POS_control(FDCAN_TxFrame_TypeDef *TxFrame , DM_can_id_e id , float P_des , float V_des)
{
	uint8_t *vbuf;
    uint8_t *pbuf;
	uint8_t data[8];
	vbuf=(uint8_t*)&V_des;
    pbuf=(uint8_t*)&P_des;
	
    TxFrame->Header.Identifier = id + DM_MODE_POS;
    TxFrame->Header.DataLength = 8;

	data[0] = *pbuf;
    data[1] = *(pbuf+1);
    data[2] = *(pbuf+2);
    data[3] = *(pbuf+3);
    data[4] = *vbuf;
    data[5] = *(vbuf+1);
    data[6] = *(vbuf+2);
    data[7] = *(vbuf+3);

    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, data);
}

/*-------------------------------------------------达秒电机--------------------------------------------------------------------*/

/*--------------------------------------------------大疆电机控制-------------------------------------------------------------------*/
//大疆电机控制
/*数组型*/
// void DJ_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame ,DJ_can_id_e id ,int16_t DJ_motor_speed[4])
// {
//     TxFrame->Header.Identifier = id;
//     TxFrame->Header.DataLength = 8;

//     TxFrame->Data[0] = DJ_motor_speed[0] >> 8;
//     TxFrame->Data[1] = DJ_motor_speed[0];
//     TxFrame->Data[2] = DJ_motor_speed[1] >> 8;
//     TxFrame->Data[3] = DJ_motor_speed[1];
//     TxFrame->Data[4] = DJ_motor_speed[2] >> 8;
//     TxFrame->Data[5] = DJ_motor_speed[2];
//     TxFrame->Data[6] = DJ_motor_speed[3] >> 8;
//     TxFrame->Data[7] = DJ_motor_speed[3];

//     HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, TxFrame->Data);
    
// }

/*单个型*/
void DJ_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame ,DJ_can_id_e id ,int16_t motor0,int16_t motor1,int16_t motor2,int16_t motor3)
{
    TxFrame->Header.Identifier = id;
    TxFrame->Header.DataLength = 8;

    TxFrame->Data[0] = motor0 >> 8;
    TxFrame->Data[1] = motor0;
    TxFrame->Data[2] = motor1 >> 8;
    TxFrame->Data[3] = motor1;
    TxFrame->Data[4] = motor2 >> 8;
    TxFrame->Data[5] = motor2;
    TxFrame->Data[6] = motor3 >> 8;
    TxFrame->Data[7] = motor3;

    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, TxFrame->Data);
    
}

/**
  * @brief          发送ID为0x700的CAN包,它会设置3508电机进入快速设置ID
  * @param[in]      none
  * @retval         none
  */
void CAN_cmd_chassis_reset_ID(FDCAN_TxFrame_TypeDef *TxFrame)
{
    TxFrame->Header.Identifier = 0x700;
    TxFrame->Header.DataLength = 8;

    TxFrame->Data[0] = 0;
    TxFrame->Data[1] = 0;
    TxFrame->Data[2] = 0;
    TxFrame->Data[3] = 0;
    TxFrame->Data[4] = 0;
    TxFrame->Data[5] = 0;
    TxFrame->Data[6] = 0;
    TxFrame->Data[7] = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, TxFrame->Data);
}

/*--------------------------------------------------大疆电机控制-------------------------------------------------------------------*/

/*---------------------------------------------------------------------------数据变换---------------------------------------------------------------*/
/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
	/* Converts a float to an unsigned int, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}
/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	/* converts unsigned int to float, given range and number of bits */
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/**
************************************************************************
* @brief:      float_to_sint: 浮点数转换为有符号整数函数
* @param[in]:  x_float: 待转换的浮点数
* @param[in]:  x_min:   范围最小值
* @param[in]:  x_max:   范围最大值
* @param[in]:  bits:    目标有符号整数的位数（含符号位）
* @retval:     有符号整数结果，范围为 [-2^(bits-1), 2^(bits-1)-1]
* @details:    将给定的浮点数 x_float 在指定范围 [x_min, x_max] 内进行线性映射，
*              映射结果为一个指定位数的有符号整数。若输入超出范围则进行限幅处理。
*              例如 bits=16 时，结果范围为 [-32768, 32767]
************************************************************************
**/
int float_to_sint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to a signed int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    float val;

    /* Limiting input to range */
    if (x_float < x_min) x_float = x_min;
    if (x_float > x_max) x_float = x_max;

    val = (x_float - offset) * ((float)(1 << bits)) / span;
    return (int)val - (1 << (bits - 1));
}

/**
************************************************************************
* @brief:      sint_to_float: 有符号整数转换为浮点数函数
* @param[in]:  x_int:  待转换的有符号整数
* @param[in]:  x_min:  范围最小值
* @param[in]:  x_max:  范围最大值
* @param[in]:  bits:   有符号整数的位数（含符号位）
* @retval:     浮点数结果，范围为 [x_min, x_max]
* @details:    将给定的有符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，
*              映射结果为一个浮点数。与 float_to_sint 互为逆运算。
*              例如 bits=16 时，输入范围 [-32768, 32767] 映射到 [x_min, x_max]
************************************************************************
**/
float sint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* Converts a signed int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)(x_int + (1 << (bits - 1)))) * span / ((float)(1 << bits)) + offset;
}
/*---------------------------------------------------------------------------数据变换---------------------------------------------------------------*/

