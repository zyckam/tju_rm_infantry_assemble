/*
calculate task code there
*/
#include "calculate_task.h"

void calculate_task(void const *argument)
{
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        vTaskDelayUntil(&system_clock, 1);
    }
}