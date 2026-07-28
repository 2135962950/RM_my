#include "bsp_can.h"
#include "fdcan.h"


FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;
FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;
FDCAN_RxFrame_TypeDef FDCAN3_RxFrame;

//fdcan1发送设置结构体
FDCAN_TxFrame_TypeDef hfdcan1TxFrame = 
{
    .hcan = &hfdcan1,                                 //使用can1发送
    .Header.IdType = FDCAN_STANDARD_ID,               //ID类型:标准ID
    .Header.TxFrameType = FDCAN_DATA_FRAME,           //数据帧
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,   //CAN发送错误提示
    .Header.BitRateSwitch = FDCAN_BRS_OFF,            //波特率切换关闭
    .Header.FDFormat = FDCAN_CLASSIC_CAN,             //经典CAN模式
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,  //不存储发送事件
    .Header.MessageMarker = 0,                        //消息标记为0
};

FDCAN_TxFrame_TypeDef hfdcan2TxFrame = 
{
    .hcan = &hfdcan2,                                 //使用can2发送
    .Header.IdType = FDCAN_STANDARD_ID,               //ID类型:标准ID
    .Header.TxFrameType = FDCAN_DATA_FRAME,           //数据帧
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,   //CAN发送错误提示
    .Header.BitRateSwitch = FDCAN_BRS_OFF,            //波特率切换关闭
    .Header.FDFormat = FDCAN_CLASSIC_CAN,             //经典CAN模式
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,  //不存储发送事件
    .Header.MessageMarker = 0,                        //消息标记为0
};

FDCAN_TxFrame_TypeDef hfdcan3TxFrame = 
{
    .hcan = &hfdcan3,                                 //使用can3发送
    .Header.IdType = FDCAN_STANDARD_ID,               //ID类型:标准ID
    .Header.TxFrameType = FDCAN_DATA_FRAME,           //数据帧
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

    // ---------- FDCAN1 配置 ----------
    HAL_FDCAN_ConfigFilter(&hfdcan1,&FDCAN_RXFilter);         //将上述配置到CAN1     
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE,FDCAN_FILTER_REMOTE);//开启CAN1的全局过滤,就是开启过滤器
    HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);    //打开FIFO0区的新数据接收中断
    HAL_FDCAN_Start(&hfdcan1);                               //开启FDCAN1
    
    // ---------- FDCAN2 配置 ----------
    HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN_RXFilter);           //配置到CAN2
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan2);

    // ---------- FDCAN3 配置 ----------
    HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN_RXFilter);           //配置到CAN3
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan3);
}







