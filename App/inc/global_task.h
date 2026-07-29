#ifndef __GLOBAL_TASK_H
#define __GLOBAL_TASK_H

#include "main.h"

// typedef struct
// {
//     float yaw_continous;   // 偏航角 (rad) 连续角度
//     float pitch;           // 俯仰角 (rad) 


// }global_state_t;





void HAL_TIM24_Callback_global_task();
void HAL_FDCAN_RxFifo0Callback_global_task();


#endif
