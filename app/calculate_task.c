/*
calculate task code there
*/
#include "calculate_task.h"
#include "main_task.h"
#include "arm_math.h"
void calculate_task(void const *argument)
{
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();

        taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock, 1);
    }
}
void assemble_calculate_loop(assemble_chassis_t *A)
{
    switch (A->rc_mode)
    {
    case MODE1:
        break;
    case MODE2:
        helm_omni_merge_calculate(A);
        break;
    case MODE3:
        break;
    case MODE4:
        break;
    case MODE5:
        break;
    case MODE6:
        break;
    case MODE7:
        break;
    default:
        break;
    }
}

void helm_omni_merge_calculate(assemble_chassis_t *A)
{
    // calculate the helm omni merge
    helm_omni_state_t *H = &A->helm_omni_state;
    // calculate the helm angle
    for (int i = 0; i < 2; i++)
    {
        H->helm_angle[i] = A->chassis_config->helm_config[i].angle_offset;
    }
}