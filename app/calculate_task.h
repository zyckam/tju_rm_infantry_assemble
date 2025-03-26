#ifndef CALCULATE_TASK_H
#define CALCULATE_TASK_H
#include "cmsis_os.h"
#include "task.h"
#include "stdint.h"
#include "pid.h"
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
    float leg_height;
    float leg_length;
    float leg_height_set;
} leg_state_t;

typedef struct
{
    float k11;
    float k12;
    float k13;
    float k14;
    float k15;
    float k16;

    float k21;
    float k22;
    float k23;
    float k24;
    float k25;
    float k26;
} lqr_para_t;

typedef struct
{
    /*input*/
    float x_err;
    float v_err;
    float pitch_err;
    float pitch_v_err;
    float alpha_err;
    float alpha_v_err;

    float output_wheel_torque;
    float output_joint_torque;
} lqr_state_t;
typedef struct
{
    leg_state_t leg_state;
    lqr_para_t lqr_para[1];
    lqr_state_t lqr_state;
    pid_type_def leg_vertical_pid[1];
    pid_type_def leg_roll_pid[1];
    /*关节角度  相对摆角*/
    float theta_1;
    float theta_2;
    float theta_3;

    /*末端坐标*/
    float G3_x;
    float G3_y;

    /* final matrix*/
    float matrix_convert[4];
    /*力*/
    float Tp;
    float F;
    /*output joint torque*/
    float T1;
    float T2;
} leg_caculate_t;

void calculate_task(void const *argument);

#endif // CALCULATE_TASK_H