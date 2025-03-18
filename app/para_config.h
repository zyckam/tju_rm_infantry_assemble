#ifndef PARA_CONFIG_H
#define PARA_CONFIG_H
#include "pid.h"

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