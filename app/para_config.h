#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

#define LQR_PARA_CONFIG \
    {                   \
        .k11 = -2.2f,   \
        .k12 = -1.96f,  \
        .k13 = -20.0f,  \
        .k14 = -0.95f,  \
        .k15 = -22.4f,  \
        .k16 = -1.6f,   \
        .k21 = 1.95f,   \
        .k22 = 3.8f,    \
        .k23 = 100.6f,  \
        .k24 = 1.2f,    \
        .k25 = 37.3f,   \
        .k26 = 1.29f,   \
    }

#define LEG_CONSISTANT_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.35f,          \
        .Ki = 0.001f,         \
        .Kd = 0.001f,         \
        .max_out = 0.75f,     \
        .max_iout = 0.01f,    \
    }

#define CHASSIS_FOLLOW_V_PID  \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.1f,           \
        .Ki = 0.001f,         \
        .Kd = 0.01f,          \
        .max_out = 3.95f,     \
        .max_iout = 0.1f,     \
    }
#define CHASSIS_FOLLOW_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.5f,           \
        .Ki = 0.001f,         \
        .Kd = 0.01f,          \
        .max_out = 4.65f,     \
        .max_iout = 0.1f,     \
    }
// #define CHASSIS_FOLLOW_PID    \
    // {                         \
    //     .mode = PID_POSITION, \
    //     .Kp = 2.8f,           \
    //     .Ki = 0.07f,          \
    //     .Kd = 0.95f,          \
    //     .max_out = 2.85f,     \
    //     .max_iout = 0.1f,     \
    // }
#define LEFT_WHEEL_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2500.0f,        \
        .Ki = 0.0f,           \
        .Kd = 5.5f,           \
        .max_out = 15000.0f,  \
        .max_iout = 300.0f,   \
    }

#define RIGHT_WHEEL_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2500.0f,        \
        .Ki = 0.0f,           \
        .Kd = 5.5f,           \
        .max_out = 15000.0f,  \
        .max_iout = 300.0f,   \
    }
#define LEFT_LEG_VERTICAL_V_PID \
    {                           \
        .mode = PID_POSITION,   \
        .Kp = 1.15f,            \
        .Ki = 0.001f,           \
        .Kd = 0.001f,           \
        .max_out = 50.0f,       \
        .max_iout = 0.2f,       \
    }
#define RIGHT_LEG_VERTICAL_V_PID \
    {                            \
        .mode = PID_POSITION,    \
        .Kp = 1.15f,             \
        .Ki = 0.001f,            \
        .Kd = 0.001f,            \
        .max_out = 50.0f,        \
        .max_iout = 0.2f,        \
    }
#define LEFT_LEG_VERTICAL_PID \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 140.0f,         \
        .Ki = 0.05f,          \
        .Kd = 100.01f,        \
        .max_out = 50.0f,     \
        .max_iout = 0.2f,     \
    }
#define RIGHT_LEG_VERTICAL_PID \
    {                          \
        .mode = PID_POSITION,  \
        .Kp = 140.0f,          \
        .Ki = 0.05f,           \
        .Kd = 80.01f,          \
        .max_out = 50.0f,      \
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
        .Kp = 0.2f,           \
        .Ki = 0.005f,         \
        .Kd = 0.0f,           \
        .max_out = 0.09f,     \
        .max_iout = 0.004f,   \
    }

#define LEFT_HELM_PID         \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.5f,           \
        .Ki = 0.03f,          \
        .Kd = 10.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }
#define RIGHT_HELM_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.5f,           \
        .Ki = 0.03f,          \
        .Kd = 10.1f,          \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }

#endif // PARA_CONFIG_H