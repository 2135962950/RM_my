#ifndef __BSP_CAN_H
#define __BSP_CAN_H
#include "main.h"




//fdcan发送结构体
typedef struct 
{
    FDCAN_HandleTypeDef *hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t      Data[8];
}FDCAN_TxFrame_TypeDef;

//fdcan接收结构体
typedef struct 
{
    FDCAN_HandleTypeDef *hcan;
    FDCAN_RxHeaderTypeDef Header;
    uint8_t      Data[8];
}FDCAN_RxFrame_TypeDef;


extern FDCAN_TxFrame_TypeDef hfdcan1TxFrame ;
extern FDCAN_TxFrame_TypeDef hfdcan2TxFrame ;
extern FDCAN_TxFrame_TypeDef hfdcan3TxFrame ;
extern FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;
extern FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;
extern FDCAN_RxFrame_TypeDef FDCAN3_RxFrame;



void can_filter_init();



#endif
