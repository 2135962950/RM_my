#include "global_task.h"
#include "cmsis_os2.h"
#include "can_RT.h"
#include "pid.h"


void StartgiobalTask(void *argument)
{
    (void)argument;
    for(;;)
    {
        osDelay(1);
    }

}


void HAL_TIM24_Callback_global_task()
{

}


void HAL_FDCAN_RxFifo0Callback_global_task()
{

}
