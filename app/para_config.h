#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

#define LQR_PARA_CONFIG \
    {                   \
        .k11 = 0.23,    \
        .k12 = 0.36f,   \
        .k13 = 5.5f,    \
        .k14 = 1.15f,   \
        .k15 = -0.8f,   \
        .k16 = -0.02f,  \
        .k21 = -0.1f,   \
        .k22 = -0.1f,   \
        .k23 = -4.3f,   \
        .k24 = -0.06f,  \
        .k25 = 2.2f,    \
        .k26 = 0.02f,   \
    }

#define LEG_CONSISTANT_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.65f,          \
        .Ki = 0.001f,         \
        .Kd = 0.001f,         \
        .max_out = 0.35f,     \
        .max_iout = 0.01f,    \
    }

#define CHASSIS_FOLLOW_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.9f,           \
        .Ki = 0.001f,         \
        .Kd = 0.01f,          \
        .max_out = 0.65f,     \
        .max_iout = 0.01f,    \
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
        .Kp = 110.0f,         \
        .Ki = 0.05f,          \
        .Kd = 10.0f,          \
        .max_out = 50.0f,     \
        .max_iout = 0.2f,     \
    }
#define RIGHT_LEG_VERTICAL_PID \
    {                          \
        .mode = PID_POSITION,  \
        .Kp = 100.0f,          \
        .Ki = 0.5f,            \
        .Kd = 40.0f,           \
        .max_out = 40.0f,      \
        .max_iout = 0.7f,      \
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
        .max_iout = 0.004f,   \
    }

#define LEFT_HELM_PID         \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.5f,           \
        .Ki = 0.03f,          \
        .Kd = 10.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }
#define RIGHT_HELM_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.5f,           \
        .Ki = 0.03f,          \
        .Kd = 10.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }

#endif // PARA_CONFIG_H