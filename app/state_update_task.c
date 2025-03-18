#include "state_update_task.h"

void state_update_task(void const *argument)
{
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        vTaskDelayUntil(&system_clock, 1);
    }
}
