#ifndef MAIN_TASK_H
#define MAIN_TASK_H

#include "stdint.h"
#include "chassis_config.h"
#include "pid.h"

typedef enum
{
    MODE1 = 0,
    MODE2,
    MODE3,
    MODE4,
    MODE5,
    MODE6,
    MODE7,

} rc_mode_t;

typedef enum
{
    CHASSIS_NONE = 0,
    CHASSIS_NORM,
    CHASSIS_WHEEL_LEG,
    CHASSIS_WHEEL_LEG_FOLLOW,
    CHASSIS_STOP,
    CHASSIS_FOLLOW,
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
/** Define the structure for initialization state */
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
    pid_type_def helm_pid_config[2];
    pid_type_def wheel_pid_config[2];
} pid_config_t;

typedef struct
{

}

typedef struct
{
    rc_mode_t rc_mode;
    chassis_mode_t chassis_mode;
    leg_mode_t leg_mode;
    init_state_t init_state;
    const chassis_config_t chassis_config;
    const pid_config_t pid_config;
} assemble_chassis_t;

void main_task(void const *argument);
#endif
