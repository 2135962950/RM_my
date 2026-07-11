#include "bsp_can.h"
#include "fdcan.h"

FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;
FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;


//fdcan1发送设置结构体
FDCAN_TxFrame_TypeDef hfdcan1TxFrame = 
{
    .hcan = &hfdcan1,                                 //使用can1发送
    .Header.IdType = FDCAN_STANDARD_ID,               //ID类型:标准ID
    .Header.TxFrameType = FDCAN_DATA_FRAME,           //数据帧
    // .Header.DataLength = 8,                           //数据长度8字节
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,   //CAN发送错误提示
    .Header.BitRateSwitch = FDCAN_BRS_OFF,            //波特率切换关闭
    .Header.FDFormat = FDCAN_CLASSIC_CAN,             //经典CAN模式
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,  //不存储发送事件
    .Header.MessageMarker = 0,                        //消息标记为0
};



void can_filter_init()
{
    //配置RX滤波器   
    FDCAN_FilterTypeDef FDCAN_RXFilter;

    FDCAN_RXFilter.IdType=FDCAN_STANDARD_ID;                       //标准ID
    FDCAN_RXFilter.FilterIndex=0;                                  //滤波器编号                  
    FDCAN_RXFilter.FilterType=FDCAN_FILTER_MASK;                   //滤波器类型 MASK模式
    FDCAN_RXFilter.FilterConfig=FDCAN_FILTER_TO_RXFIFO0;           //选择哪个FIFO区接收
    FDCAN_RXFilter.FilterID1=0x00000000;                               
    FDCAN_RXFilter.FilterID2=0x00000000;                               

    HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN_RXFilter);         //将上述配置到CAN1     
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE,FDCAN_FILTER_REMOTE);//开启CAN1的全局过滤,就是开启过滤器
    HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);    //打开FIFO0区的新数据接收中断

    HAL_FDCAN_Start(&hfdcan1);                               //开启FDCAN1

}


//使能达秒电机
void DM_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame)
{
    TxFrame->Header.Identifier = 0x201;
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
void DM_Motor_Disable(FDCAN_TxFrame_TypeDef *TxFrame)
{
    TxFrame->Header.Identifier = 0x201;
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


//达秒电机控制
void DM_Motor_control(FDCAN_TxFrame_TypeDef *TxFrame , float target_speed)
{
	uint8_t *vbuf;
	uint8_t data[4];
	vbuf=(uint8_t*)&target_speed;
	
    TxFrame->Header.Identifier = 0x201;
    TxFrame->Header.DataLength = 4;

	data[0] = *vbuf;
    data[1] = *(vbuf+1);
    data[2] = *(vbuf+2);
    data[3] = *(vbuf+3);
	
    HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan, &TxFrame->Header, data);
}





