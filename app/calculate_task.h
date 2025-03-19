#ifndef CALCULATE_TASK_H
#define CALCULATE_TASK_H
#include "cmsis_os.h"
#include "task.h"
#include "stdint.h"

/*MODE2 control*/
typedef struct
{
    /* data */
    float vx_set;
    float vy_set;
    float w_set;

    float helm_angle[2];
    float helm_angle_set[2]; /*helm angle reverse is +*/
    float chassis_angle;     /*chassis angle reverse is +*/

    float wheel_speed_set[2];
    float wheel_degrade_gain[2];
} helm_omni_state_t;

void calculate_task(void const *argument);

#endif // CALCULATE_TASK_H