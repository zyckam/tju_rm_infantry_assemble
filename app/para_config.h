#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

#define LQR_PARA_CONFIG \
    {                   \
        .k11 = -0.79f,  \
        .k12 = -2.02f,  \
        .k13 = -25.3f,  \
        .k14 = -0.68f,  \
        .k15 = -33.8f,  \
        .k16 = -1.3f,   \
        .k21 = 0.45f,   \
        .k22 = 2.2f,    \
        .k23 = 182.6f,  \
        .k24 = 1.1f,    \
        .k25 = 63.3f,   \
        .k26 = 1.19f,   \
    }

#define LQR_PARA_FOUR_CONFIG \
    {                        \
        .k22 = 1.2f,         \
        .k23 = 0.0f,         \
        .k24 = 0.0f,         \
        .k25 = 2.0f,         \
        .k26 = 0.1f,         \
    }

#define LQR_PARA_UPSTAIR_CONFIG \
    {                           \
        .k22 = 2.5f,            \
        .k23 = 200.0f,          \
        .k24 = 0.85f,           \
        .k25 = 60.0f,           \
        .k26 = 0.8f,            \
    }
#define GRAV_FIT_PID          \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.9f,           \
        .Ki = 0.03f,          \
        .Kd = 0.00f,          \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#define LEG_CONSISTANT_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.95f,          \
        .Ki = 0.001f,         \
        .Kd = 0.01f,          \
        .max_out = 1.75f,     \
        .max_iout = 0.0f,     \
    }

#define CHASSIS_FOLLOW_V_PID  \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 1.1f,           \
        .Ki = 0.01f,          \
        .Kd = 0.1f,           \
        .max_out = 4.95f,     \
        .max_iout = 0.002f,   \
    }
#define CHASSIS_FOLLOW_PID    \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.7f,           \
        .Ki = 0.04f,          \
        .Kd = 4.2f,           \
        .max_out = 2.95f,     \
        .max_iout = 0.00f,    \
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
        .Kd = 10.5f,          \
        .max_out = 15000.0f,  \
        .max_iout = 300.0f,   \
    }

#define RIGHT_WHEEL_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2500.0f,        \
        .Ki = 0.0f,           \
        .Kd = 10.5f,          \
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
        .Kp = 240.0f,         \
        .Ki = 0.005f,         \
        .Kd = 900.01f,        \
        .max_out = 70.0f,     \
        .max_iout = 0.0f,     \
    }
#define RIGHT_LEG_VERTICAL_PID \
    {                          \
        .mode = PID_POSITION,  \
        .Kp = 240.0f,          \
        .Ki = 0.005f,          \
        .Kd = 900.01f,         \
        .max_out = 70.0f,      \
        .max_iout = 0.0f,      \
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
        .Kp = 0.45f,          \
        .Ki = 0.0f,           \
        .Kd = 2.6f,           \
        .max_out = 0.1f,      \
        .max_iout = 0.00f,    \
    }

#define LEFT_HELM_PID         \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.9f,           \
        .Ki = 0.03f,          \
        .Kd = 2.1f,           \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }
#define RIGHT_HELM_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 2.9f,           \
        .Ki = 0.03f,          \
        .Kd = 2.1f,           \
        .max_out = 9.0f,      \
        .max_iout = 0.15f,    \
    }

#endif // PARA_CONFIG_H