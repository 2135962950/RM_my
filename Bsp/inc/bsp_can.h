#ifndef __BSP_CAN_H__
#define __BSP_CAN_H__
#include "main.h"


typedef struct 
{
    FDCAN_HandleTypeDef *hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t      Data[8];
}FDCAN_TxFrame_TypeDef;

typedef struct 
{
    FDCAN_HandleTypeDef *hcan;
    FDCAN_RxHeaderTypeDef Header;
    uint8_t      Data[8];
}FDCAN_RxFrame_TypeDef;


extern FDCAN_TxFrame_TypeDef hfdcan1TxFrame ;




void can_filter_init();
void DM_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame);
void DM_Motor_Disable(FDCAN_TxFrame_TypeDef *TxFrame);
void DM_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame , float target_speed);



#endif
