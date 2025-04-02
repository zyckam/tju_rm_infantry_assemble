#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

#define LQR_PARA_CONFIG \
    {                   \
        .k11 = 1.0f,    \
        .k12 = 1.0f,    \
        .k13 = 1.0f,    \
        .k14 = 1.0f,    \
        .k15 = 1.0f,    \
        .k16 = 1.0f,    \
        .k21 = 1.0f,    \
        .k22 = 1.0f,    \
        .k23 = 1.0f,    \
        .k24 = 1.0f,    \
        .k25 = 1.0f,    \
        .k26 = 1.0f,    \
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
        .Kp = 200.0f,         \
        .Ki = 1.0f,           \
        .Kd = 0.1f,           \
        .max_out = 1000.0f,   \
        .max_iout = 30.0f,    \
    }

#define RIGHT_WHEEL_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 200.0f,         \
        .Ki = 1.0f,           \
        .Kd = 0.1f,           \
        .max_out = 1000.0f,   \
        .max_iout = 30.0f,    \
    }

#define LEFT_LEG_VERTICAL_PID \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 16.0f,          \
        .Ki = 0.05f,          \
        .Kd = 200.0f,         \
        .max_out = 20.0f,     \
        .max_iout = 0.2f,     \
    }
#define RIGHT_LEG_VERTICAL_PID \
    {                          \
        .mode = PID_POSITION,  \
        .Kp = 20.0f,           \
        .Ki = 0.05f,           \
        .Kd = 200.0f,          \
        .max_out = 20.0f,      \
        .max_iout = 0.2f,      \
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
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }

#define LEFT_HELM_PID         \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.9f,           \
        .Ki = 0.001f,         \
        .Kd = 50.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.01f,    \
    }
#define RIGHT_HELM_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.9f,           \
        .Ki = 0.001f,         \
        .Kd = 50.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.01f,    \
    }

#endif // PARA_CONFIG_H