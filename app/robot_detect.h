#ifndef ROBOT_DETECT_H
#define ROBOT_DETECT_H
#include "stdint.h"
// Your code goes here
typedef struct
{
    struct
    {
        float go_8010_period[4];
        uint32_t go_8010_count[4];

        float dm_period[2];
        uint32_t dm_count[2];

        float dji_period[2];
        uint32_t dji_count[2];
        /* data */
    } motor_recv_period;

} robot_period_t;
#endif // ROBOT_CAPABILITY_H