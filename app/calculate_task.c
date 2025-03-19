/*
calculate task code there
*/
#include "calculate_task.h"
#include "main_task.h"
#include "arm_math.h"
#include "math.h"
void calculate_task(void const *argument)
{
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        assemble_calculate_loop(&acv);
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
    // Coordinate s is earth coordinate
    // go forward is x +
    // go left is y +
    if (H->vx_set == 0)
    {
        H->vx_set = 0.0001f;
    }
    float cnd_s_angle_set = atanf(H->vy_set / H->vx_set);

    for (uint8_t i = 0; i < 2; i++)
    {
        H->helm_angle_set[i] = cnd_s_angle_set + H->chassis_angle;
        H->wheel_degrade_gain[i] = 1 - fabs(H->helm_angle_set[i] - H->helm_angle[i]);
        if (H->wheel_degrade_gain[i] < 0.4f)
        {
            H->wheel_degrade_gain[i] = 0.4f;
        }
    }
    H->wheel_speed_set[0] = H->vx_set * arm_cos_f32(H->helm_angle_set[0]) + H->vy_set * arm_sin_f32(H->helm_angle_set[0]) + H->w_set;
    H->wheel_speed_set[1] = H->vx_set * arm_cos_f32(H->helm_angle_set[1]) + H->vy_set * arm_sin_f32(H->helm_angle_set[1]) - H->w_set;

    H->wheel_speed_set[0] *= H->wheel_degrade_gain[0];
    H->wheel_speed_set[1] *= H->wheel_degrade_gain[1];
}