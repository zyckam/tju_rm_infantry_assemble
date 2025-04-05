#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

#define LQR_PARA_CONFIG \
    {                   \
        .k11 = -0.2f,   \
        .k12 = -0.2f,   \
        .k13 = 1.0f,    \
        .k14 = 0.1f,    \
        .k15 = 0.5f,    \
        .k16 = 0.1f,    \
        .k21 = 0.1f,    \
        .k22 = 0.2f,    \
        .k23 = -0.7f,   \
        .k24 = -0.1f,   \
        .k25 = -2.6f,   \
        .k26 = -0.1f,   \
    }

#define CHASSIS_FOLLOW_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }

#define LEFT_WHEEL_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1500.0f,        \
        .Ki = 1.0f,           \
        .Kd = 0.5f,           \
        .max_out = 5000.0f,   \
        .max_iout = 300.0f,   \
    }

#define RIGHT_WHEEL_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1500.0f,        \
        .Ki = 1.0f,           \
        .Kd = 0.5f,           \
        .max_out = 5000.0f,   \
        .max_iout = 300.0f,   \
    }

#define LEFT_LEG_VERTICAL_PID \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 40.0f,          \
        .Ki = 0.05f,          \
        .Kd = 40.0f,          \
        .max_out = 20.0f,     \
        .max_iout = 3.2f,     \
    }
#define RIGHT_LEG_VERTICAL_PID \
    {                          \
        .mode = PID_POSITION,  \
        .Kp = 40.0f,           \
        .Ki = 0.5f,            \
        .Kd = 40.0f,           \
        .max_out = 20.0f,      \
        .max_iout = 3.2f,      \
    }

// {
//     .mode = PID_POSITION,
//     .Kp = 40.0f,
//     .Ki = 0.05f,
//     .Kd = 200.0f,
//     .max_out = 20.0f,
//     .max_iout = 0.2f,
// }
#define LEG_ROLL_PID          \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.2f,           \
        .Ki = 0.005f,         \
        .Kd = 0.0f,           \
        .max_out = 0.09f,     \
        .max_iout = 0.01f,    \
    }

#define LEFT_HELM_PID         \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.1f,           \
        .Ki = 0.01f,          \
        .Kd = 90.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.1f,     \
    }
#define RIGHT_HELM_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.1f,           \
        .Ki = 0.01f,          \
        .Kd = 90.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.1f,     \
    }

#endif // PARA_CONFIG_H