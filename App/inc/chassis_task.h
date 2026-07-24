#ifndef __CHASSIS_H
#define __CHASSIS_H

// #include "main.h"


void HAL_TIM24_Callback_chassis_task();  //1ms
void HAL_FDCAN_RxFifo0Callback_chassis_task(void);


#endif

