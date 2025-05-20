#ifndef FDCAN_TASK_H
#define FDCAN_TASK_H
#include "main.h"
#include "stdint.h"
#include "remote_control.h"
#define DM_8009P_USED
// #define GO_8010_USED
typedef enum
{
    /* data */
    REC_DM_LEFT = 0X002,
    REC_DM_RIGHT = 0X001,

    SED_DM_8009P_1 = 0X012,
    SED_DM_8009P_2 = 0X011,
    SED_DM_8009P_3 = 0X013,
    SED_DM_8009P_4 = 0X014,

    REC_DM_8009P_1 = 0X022,
    REC_DM_8009P_2 = 0X021,
    REC_DM_8009P_3 = 0X023,
    REC_DM_8009P_4 = 0X024,

    SED_WHEEL = 0X200, /*0x200 control 1,2,3,4,*/
    REC_WHEEL_LEFT = 0X203,
    REC_WHEEL_RIGHT = 0X202,
    REC_POWER_CALI = 0X212,
    /*底盘像云台通信ID*/
    CHASSIS_TO_GIMBAL_ID = 0X222,
    /*云台向底盘通信ID*/
    GIMBAL_TO_CHASSIS_ID = 0X223,
    /*底盘向电容发送ID*/
    CHASSIS_TO_CAP = 0x401,
    /*电容向底盘发送ID*/
    CAP_TO_CHASSIS = 0x402,
    FDCAN_6020_YAW_ID = 0x205,
} fdcan1_id_t;

typedef enum
{
    /* data */
    SED_TOF_ID = 0X402,
    REC_TOF_ID = 0X207,

} fdcan3_id_t;

void fdcan_task(void const *argument);
const RC_ctrl_t *get_gimbal_control_point();
#endif