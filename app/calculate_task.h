#ifndef CALCULATE_TASK_H
#define CALCULATE_TASK_H
#include "cmsis_os.h"
#include "task.h"
#include "stdint.h"
#include "pid.h"
#include "Average_Filter.h"
#include "Butterworth_Filter.h"
#include "user_lib.h"
#include "TD.h"

typedef enum
{
    UPSTAIR_INIT = 0,
    UPSTAIR_UP = 1,
    UPSTAIR_CONTRACT = 2,
    UPSTAIR_OK = 3,
} upstair_e;

/*WHEEL_NORMAL_MODE control*/
typedef struct
{
    uint8_t upstair_process;
    float upstair_time;
    /* data */

    float vx_set;
    float vy_set;
    float w_set;
    ramp_function_source_t vx_rp;
    ramp_function_source_t vy_rp;
    float helm_angle_set[2]; /*helm angle reverse is +*/

    float chassis_angle;     /*chassis angle reverse is +*/
    float chassis_angle_set; /*chassis angle reverse is +*/

    float wheel_speed_set[2];
    float wheel_degrade_gain[2];

    float init_speed;
    pid_type_def wheel_speed_pid[2];
    pid_type_def helm_angle_pid[2];

    ramp_function_source_t joint1_rp[2];
    ramp_function_source_t joint2_rp[2];

    float output_joint_forward_torque[2];

    int16_t output_wheel_current[2];
    float output_helm_torque[2];
} helm_omni_state_t;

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
    float chassis_height;
    float chassis_angle;
    float chassis_angle_set;
    float leg_height[2];

    float leg_height_set[2];
    float leg_length[2];
    //
    float leg_length_last[2];
    float leg_length_v[2];
    float leg_length_v_last[2];
    float leg_length_acc[2];

    float x_set;
    float w_set;
    float vx_set;
    float vy_set;

    float x;
    float v;
    float v_kf;
    float acc_x_bf;
    float x_err;
    float v_err;
    float pitch_err;
    float pitch_v_err;
    float pitch_v_err_bw;

    float yaw_v_bw;
    float alpha_err[2];
    float alpha_v_err[2];

    float output_joint_torque[2];
    float output_wheel_torque[2];
} leg_wheel_state_t;

typedef struct
{
    float joint1_pos_set[2];
    float joint2_pos_set[2];
    float joint1_pos_target[2];
    float joint2_pos_target[2];
    uint8_t state[2];
} leg_wheel_turn_around_t;

typedef struct
{
    Butter_worth_Filter_t acc_x_bw;
    Butter_worth_Filter_t theta3_dot_bw[2];
    Butter_worth_Filter_t pitch_v_bw;
    Butter_worth_Filter_t yaw_v_bw;
    Butter_worth_Filter_t power_ratio_bw;
    Butter_worth_Filter_t leg_height_bw[2];
    TD_t leg_height_set_td;

} filter_user_t;
typedef struct
{
    uint8_t crossing_upstair_process;
    uint8_t joint1_ok[2];
    uint8_t joint2_ok[2];

    leg_wheel_state_t leg_wheel_state;
    lqr_para_t lqr_para[3];
    pid_type_def leg_vertical_pid[2];
    pid_type_def leg_vertical_v_pid[2];
    pid_type_def leg_roll_pid[1];
    pid_type_def leg_consistant_pid[1];
    pid_type_def gravity_fit_pid[1];

    ramp_function_source_t vx_rp;

    float leg_consistant_conpensate;
    /*ÂÖ≥ËäÇËßíÂ∫¶  Áõ∏Â?πÊëÜËß?*/
    float theta_1[2];
    float theta_2[2];
    float theta_3[2];

    float theta_3_last[2];
    float theta_3_dot[2];
    float theta_3_dot_bf[2];
    float theta_3_dot_last[2];
    float theta_3_acc[2];
    /*Êú?Á´?ÂùêÊ†á*/
    float G3_x[2];
    float G3_y[2];

    float G3_x_dot[2];
    float G3_y_dot[2];
    /* final matrix*/
    float matrix_convert[2][4];
    /*Âä?*/
    float Tp[2];
    float F[2];
    /*output joint torque*/
    float T1[2];
    float T2[2];
    /*N calculate*/
    float Pn[2];
    float Acc_Z_Mw[2];
    float Fn[2];
} leg_wheel_caculate_t;

extern filter_user_t filter_user;
void calculate_task(void const *argument);
void clear_legwheelmode_para();
void clear_mergemode_ramp_para();
void clear_mergemode_para();
float Joint_Friction_Compensation(float torque, float forward_torque);
#endif // CALCULATE_TASK_H