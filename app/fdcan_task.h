#ifndef FDCAN_TASK_H
#define FDCAN_TASK_H
#include "main.h"
#include "stdint.h"
typedef enum
{
    /* data */
    REC_DM_LEFT = 0X005,
    REC_DM_RIGHT = 0X006,
    SED_WHEEL = 0X1FF, /*0x1ff control 5 6 7 8*/
    REC_WHEEL_LEFT = 0X207,
    REC_WHEEL_RIGHT = 0X208,

} fdcan1_id_t;

typedef enum
{
    /* data */
    SED_TOF_ID = 0X402,
    REC_TOF_ID = 0X207,

} fdcan3_id_t;

void fdcan_task(void const *argument);
#endif