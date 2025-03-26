#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H
#include "stdint.h"
#include "fdcan.h"
typedef struct
{
    int ecd;
    int last_ecd;
    int speed_rpm;
    int feedback_current;
    int temperate;

} dji_motor_feedback_t;

typedef struct
{
    int16_t current_set;

} dji_motor_ctrpara_t;

typedef struct
{
    dji_motor_ctrpara_t dji_motor_ctrpara;
    dji_motor_feedback_t dji_motor_feedback;
} dj_motor_state_t;
extern dj_motor_state_t dj_motor_state[2];
void dj_motor_send_current(FDCAN_HandleTypeDef *hcan, uint16_t can_id, int16_t current1, int16_t current2, int16_t current3, int16_t current4);
#endif