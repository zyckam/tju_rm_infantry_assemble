/*
 * mock_user_lib.h — 为 PC 端单元测试 mock 掉 user_lib.h
 * pid.c 用到了 rad_format / PI / 等宏，这里提供 PC 兼容版本
 */
#ifndef MOCK_USER_LIB_H
#define MOCK_USER_LIB_H

#include <stdint.h>
#include <math.h>

#ifndef PI
#define PI 3.14159265354f
#endif

#ifndef RADIAN_COEF
#define RADIAN_COEF 57.295779513f
#endif

/* 限制函数，用于 pid.c 和测试 */
#ifndef VAL_LIMIT
#define VAL_LIMIT(val, min, max)         \
    do                                   \
    {                                    \
        if ((val) <= (min))              \
        {                                \
            (val) = (min);               \
        }                                \
        else if ((val) >= (max))         \
        {                                \
            (val) = (max);               \
        }                                \
    } while (0)
#endif

/* 将角度限制到 [-PI, PI] */
static inline float loop_float_constrain(float Input, float minValue, float maxValue)
{
    if (Input > maxValue)
    {
        float tmp = Input - maxValue;
        int n = (int)(tmp / (maxValue - minValue));
        Input -= (n + 1) * (maxValue - minValue);
    }
    else if (Input < minValue)
    {
        float tmp = Input - minValue;
        int n = (int)(tmp / (maxValue - minValue));
        Input -= (n - 1) * (maxValue - minValue);
    }
    return Input;
}

#define rad_format(Ang) loop_float_constrain((Ang), -PI, PI)

#endif /* MOCK_USER_LIB_H */
