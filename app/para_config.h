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
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }

#define RIGHT_WHEEL_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#define LEG_VERTICAL_PID      \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }

#define LEG_ROLL_PID          \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }

#define HELM_LEFT1_PID        \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#define HELM_RIGHT1_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#define WHEEL_LEFT1_PID       \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#define WHEEL_RIGHT1_PID      \
    {                         \
        .mode = PID_POSITION, \
        .Kp = 0.0f,           \
        .Ki = 0.0f,           \
        .Kd = 0.0f,           \
        .max_out = 0.0f,      \
        .max_iout = 0.0f,     \
    }
#endif // PARA_CONFIG_H