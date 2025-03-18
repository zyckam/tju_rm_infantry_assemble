#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H
#include "stdint.h"

#define JOINT_LEFT1                 \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 65535,        \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
    }

#define JOINT_LEFT2                 \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 65535,        \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
    }
#define JOINT_RIGHT1                \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 65535,        \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
    }

#define JOINT_RIGHT2                \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 65535,        \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
    }

#define HELM_LEFT1             \
    {                          \
        .motor_type = DM_4310, \
        .encode_max = 65535,   \
        .angle_offset = 0,     \
    }

#define HELM_RIGHT1            \
    {                          \
        .motor_type = DM_4310, \
        .encode_max = 65535,   \
        .angle_offset = 0,     \
    }

#define WHEEL_LEFT1            \
    {                          \
        .motor_type = DJ_3508, \
        .encode_max = 8192,    \
        .wheel_radius = 0.076, \
    }

#define WHEEL_RIGHT1           \
    {                          \
        .motor_type = DJ_3508, \
        .encode_max = 8192,    \
        .wheel_radius = 0.076, \
    }
/* motor type */
typedef enum
{
    GO_8010 = 0,
    DM_4310,
    DJ_3508,
} motor_type_t;

/* if it`s infantry assemble
joint config
*/
typedef struct
{
    motor_type_t motor_type;
    uint64_t encode_max;
    float min_angle; // after calibration
    float max_angle;
    float min_safe_angle;
    float max_safe_angle;
    float angle_offset;
} joint_motor_config_t;

/* if it`s infantry assemble
helm config
*/
typedef struct
{
    motor_type_t motor_type;
    int encode_max;
    float angle_offset;
} helm_motor_config_t;

/* if it`s infantry assemble
wheel config
*/
typedef struct
{
    motor_type_t motor_type;
    int encode_max;
    float wheel_radius; // m
} wheel_motor_config_t;

/* if it`s infantry assemble
chassis config
*/
typedef struct
{
    /* if it`s infantry assemble*/
    joint_motor_config_t joint_config[4];
    helm_motor_config_t helm_config[2];
    wheel_motor_config_t wheel_config[2];
} chassis_config_t;

#endif // MOTOR_CONFIG_H