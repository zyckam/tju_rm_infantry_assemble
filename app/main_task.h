#ifndef MAIN_TASK_H
#define MAIN_TASK_H

#include "stdint.h"
#include "chassis_config.h"
#include "calculate_task.h"
#include "remote_control.h"
#include "ins_task.h"
#include "dm_motor.h"
#include "cap_msg.h"

#define GIMBAL_RC_OLD 1

#define HALF_ECD_RANGE 4096
#define ECD_RANGE 8191
#define MOTOR_ECD_TO_RAD 0.000766990394f // 2*  PI  /8192
typedef enum
{
    NO_CURRENT_MODE = 0,       /*no current*/
    WHEEL_NORMAL_MODE,         /*four wheel normal car*/
    SPIN_NORMAL_MODE,          /*spin mode normal car*/
    WHEEL_LEG_MODE,            /*wheel leg mode*/
    SPIN_LEG_MODE,             /*wheel leg spin mode*/
    UPSTAIR_LEG_MODE,          /*wheel leg upstair*/
    CROSSING_UPSTAIR_LEG_MODE, /*crossing wheel leg upstair*/
    TURN_AROUND_MODE,          /*joint spin*/
    LIFT_LEG_MODE,             /*lift off mode*/

} rc_mode_t;

typedef struct
{
    uint8_t leg_output : 1;
    uint8_t wheel_output : 1;
    uint8_t turn_around : 1;
    uint8_t upstair : 1;
    uint8_t set_helm_zero : 1;
    uint8_t set_joint_zero : 1;
    uint8_t set_yaw_zero : 1;
    uint8_t left_lift_off : 1;
    uint8_t right_lift_off : 1;
    uint8_t no_lift_test : 1;
    uint8_t no_gimbal_mode : 1;
    uint8_t restart_cali_motor : 1;
    uint8_t clear_total_log : 1;
    uint8_t log_init_down : 1;
    uint8_t log_stop : 1;
    uint8_t debug_stop : 1;
    uint8_t left_balance_init : 1;
    uint8_t right_balance_init : 1;

} test_flag_t;
/* Define the structure for initialization state */
typedef struct
{
    struct
    {
        uint16_t leg_init_count[4];
        uint8_t leg_init[4];
        uint8_t init_pos;
    } state_init;
    struct
    {
        struct
        {
            /** Motor online status flags for left and right sides */
            uint8_t go_8010_left1 : 1;
            uint8_t go_8010_left2 : 1;
            uint8_t dm_4310_left1 : 1;
            uint8_t dj_3508_left1 : 1;

            uint8_t go_8010_right1 : 1;
            uint8_t go_8010_right2 : 1;
            uint8_t dm_4310_right1 : 1;
            uint8_t dj_3508_right1 : 1;
        } motor_online;
        /** Device online status flags */
        uint8_t rc_online : 1;
        uint8_t imu_online : 1;
        uint8_t tof_online : 1;
        uint8_t chassis_online : 1;
        uint8_t gimbal_online : 1;
        uint8_t referee_online : 1;
        uint8_t cap_online : 1;

    } device_online;
} init_state_t;

typedef struct
{
    float *tof_distance;
    float *ins_angle;
    float *ins_gyro;
    float *ins_accl;
    float power_cali;
} sensor_state_t;

typedef struct
{
    float power_limit;
    float power_buffer;
    float buffer_rate;
} hardware_set_t;
typedef struct
{
    uint8_t debug_mode;
    test_flag_t test_flag;
    /*assemble state*/
    const chassis_config_t chassis_config;
    const RC_ctrl_t *rc_data;

    rc_mode_t rc_mode;
    init_state_t init_state;
    cap_state_t cap_state;
    sensor_state_t sensor_state;
    hardware_set_t hardware_set;
    /*control*/
    helm_omni_state_t helm_omni_state;
    leg_wheel_caculate_t leg_wheel_caculate;

    pid_type_def chassis_follow_pid[1];
    pid_type_def chassis_follow_v_pid[1];
} assemble_chassis_t;

extern assemble_chassis_t acv;
void main_task(void const *argument);
void HardFault_Handler_C(uint32_t *stack_frame);
#endif
