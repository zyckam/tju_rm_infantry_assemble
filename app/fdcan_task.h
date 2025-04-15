#ifndef FDCAN_TASK_H
#define FDCAN_TASK_H
#include "main.h"
#include "stdint.h"
typedef enum
{
    /* data */
    REC_DM_LEFT = 0X001,
    REC_DM_RIGHT = 0X002,
    SED_WHEEL = 0X200, /*0x1ff control 1,2,3,4,*/
    REC_WHEEL_LEFT = 0X202,
    REC_WHEEL_RIGHT = 0X203,
    REC_POWER_CALI = 0X212,
    /*底盘向电容发送ID*/
    CHASSIS_TO_CAP = 0x401,
    /*电容向底盘发送ID*/
    CAP_TO_CHASSIS = 0x402,
} fdcan1_id_t;

typedef enum
{
    /* data */
    SED_TOF_ID = 0X402,
    REC_TOF_ID = 0X207,

} fdcan3_id_t;

void fdcan_task(void const *argument);
void joint_motor_cali(void);
#endif