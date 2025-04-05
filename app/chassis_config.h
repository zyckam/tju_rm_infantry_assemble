#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H
#include "stdint.h"
#include "pid.h"
#include "motor_solve.h"
#define JOINT_LEFT1                 \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 32767,        \
        .poly_angle = 0,            \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
        .linear_torque = 0.63895f,  \
        .reduction_ratio = 6.33f,   \
    }

#define JOINT_LEFT2                 \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 32767,        \
        .poly_angle = 1,            \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
        .linear_torque = 0.63895f,  \
        .reduction_ratio = 6.33f,   \
    }
#define JOINT_RIGHT1                \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 32767,        \
        .poly_angle = 0,            \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
        .linear_torque = 0.63895f,  \
        .reduction_ratio = 6.33f,   \
    }

#define JOINT_RIGHT2                \
    {                               \
        .motor_type = GO_8010,      \
        .encode_max = 32767,        \
        .poly_angle = 1,            \
        .min_angle = -3.14159,      \
        .max_angle = 3.14159,       \
        .min_safe_angle = -3.14159, \
        .max_safe_angle = 3.14159,  \
        .angle_offset = 0,          \
        .linear_torque = 0.63895f,  \
        .reduction_ratio = 6.33f,   \
    }

#define HELM_LEFT1             \
    {                          \
        .motor_type = DM_4310, \
        .encode_max = 16383,   \
        .angle_offset = 0,     \
        .reduction_ratio = 10, \
    }

#define HELM_RIGHT1            \
    {                          \
        .motor_type = DM_4310, \
        .encode_max = 16383,   \
        .angle_offset = 0,     \
        .reduction_ratio = 10, \
    }

#define WHEEL_LEFT1                 \
    {                               \
        .motor_type = DJ_3508,      \
        .encode_max = 8191,         \
        .wheel_radius = 0.076,      \
        .wheel_perimeter = 0.4775f, \
        .reduction_ratio = 19,      \
    }

#define WHEEL_RIGHT1                \
    {                               \
        .motor_type = DJ_3508,      \
        .encode_max = 8191,         \
        .wheel_radius = 0.076,      \
        .wheel_perimeter = 0.4775f, \
        .reduction_ratio = 19,      \
    }

#define CHASSIS_PARA_CONFIG               \
    {                                     \
        .joint1_3_forward_torque = -0.1f, \
        .chassis_angle_offset = 0,        \
        .chassis_length = 0.6f,           \
        .chassis_width = 0.6f,            \
        .leg_l1_length = 0.180f,          \
        .leg_l2_length = 0.240f,          \
        .chassis_weight = 0,              \
        .wheel_weight_kj = 1,             \
        .chassis_min_height = 0.15f,      \
        .chassis_max_height = 0.45f,      \
        .chassis_offset_height = 0.175f,  \
        .chassis_vx_max = 2.0f,           \
        .chassis_vy_max = 2.0f,           \
        .chassis_w_max = 2.5f,            \
    }
// .leg_l1_length = 0.180f,
// .leg_l2_length = 0.26806f,
typedef struct
{
    motor_type_t motor_type;
    uint64_t encode_max;
    uint8_t poly_angle;
    float min_angle; // after calibration
    float max_angle;
    float min_safe_angle;
    float max_safe_angle;
    float angle_offset;
    float linear_torque;
    float reduction_ratio;
} joint_motor_config_t;

typedef struct
{
    motor_type_t motor_type;
    int encode_max;
    float reduction_ratio;
    float angle_offset;
} helm_motor_config_t;

typedef struct
{
    motor_type_t motor_type;
    int encode_max;
    float wheel_radius; // m
    float wheel_perimeter;
    float reduction_ratio;
} wheel_motor_config_t;

typedef struct
{
    float joint1_3_forward_torque;

    float chassis_angle_offset;
    float chassis_length;
    float chassis_width;
    float chassis_weight;
    float wheel_weight_kj;

    float chassis_min_height;
    float chassis_max_height;
    float chassis_offset_height;
    float leg_l1_length;
    float leg_l2_length;

    float chassis_vx_max;
    float chassis_vy_max; // m/s
    float chassis_w_max;  // rad/s

} chassis_para_config_t;

typedef struct
{
    /* if it`s infantry assemble*/
    joint_motor_config_t joint_config[4];
    helm_motor_config_t helm_config[2];
    wheel_motor_config_t wheel_config[2];
    chassis_para_config_t chassis_para_config[1];

} chassis_config_t;

#endif // MOTOR_CONFIG_H