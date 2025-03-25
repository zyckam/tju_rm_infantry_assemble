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

typedef struct
{
    float leg_length;
    float leg_length_set;
} leg_state_t;

typedef struct
{
    leg_state_t leg_state;
    /*关节角度  相对摆角*/
    float theta_1;
    float theta_2;
    float theta_3;

    float theta_1_dot;
    float theta_2_dot;
    float theta_3_dot;
    /*末端坐标*/
    float G3_x;
    float G3_y;

    float G3_x_dot;
    float G3_y_dot;
    /*力*/
    float Fx;
    float Fy;

    float Fc;
    float Ft;

    float Tp;
    float F;
} leg_caculate_t;

void calculate_task(void const *argument);

#endif // CALCULATE_TASK_H