#ifndef MAIN_TASK_H
#define MAIN_TASK_H

#include "stdint.h"
#include "chassis_config.h"
#include "calculate_task.h"
#include "remote_control.h"
#include "ins_task.h"
#include "dm_motor.h"
typedef enum
{
    MODE1 = 0, /*no current*/
    MODE2,     /*four wheel normal car*/
    MODE3,     /*spin mode normal car*/
    MODE4,     /*wheel leg mode*/
    MODE5,     /*wheel leg spin mode*/
    MODE6,     /*wheel leg upstair*/
    MODE7,     /*lift off mode*/

} rc_mode_t;

typedef enum
{
    CHASSIS_NONE = 0,
    CHASSIS_NORM,
    CHASSIS_WHEEL_LEG,
    CHASSIS_WHEEL_LEG_SPIN,
    CHASSIS_STOP,
    CHASSIS_SPIN,
    CHASSIS_TEST,

} chassis_mode_t;

typedef enum
{
    LEG_NONE = 0,
    LEG_INIT,
    LEG_POSITION, /* the leg gain should not be so hard*/
    LEG_NORM,
    LEG_NORM_UP,
    LEG_OFF,
} leg_mode_t;

typedef enum
{
    GO1_LEFT_1 = 0,
    GO1_LEFT_2,
    GO1_RIGHT_1,
    GO1_RIGHT_2,
    HELM_LEFT,
    HELM_RIGHT,
    WHEEL_LEFT,
    WHEEL_RIGHT,

} motor_data_addr_t;

/* Define the structure for initialization state */
typedef struct
{
    struct
    {
        uint8_t leg_init : 1;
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
} sensor_state_t;

typedef struct
{
    uint8_t debug_mode;
    /*assemble state*/
    const RC_ctrl_t *rc_data;
    rc_mode_t rc_mode;
    chassis_mode_t chassis_mode;
    leg_mode_t leg_mode;
    init_state_t init_state;
    const chassis_config_t chassis_config;
    sensor_state_t sensor_state;
    /*control*/
    helm_omni_state_t helm_omni_state;
    leg_wheel_caculate_t leg_wheel_caculate;
    pid_type_def chassis_follow_pid[1];
} assemble_chassis_t;
extern assemble_chassis_t acv;
void main_task(void const *argument);
#endif
