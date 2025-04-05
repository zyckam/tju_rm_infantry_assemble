#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H
#include "stdint.h"
#include "fdcan.h"
#define CURRENT_SET_TO_REAL_I 0.0012207f
#define REAL_I_TO_CURRENT_SET 819.2f

/*19*/
#define REAL_T_TO_REAL_I 2.8125f
#define get_dji_motor_measure(ptr, data)                                  \
    {                                                                     \
        (ptr)->last_ecd = (ptr)->ecd;                                     \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);              \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);        \
        (ptr)->feedback_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
        (ptr)->temperate = (data)[6];                                     \
    }

typedef struct
{
    uint16_t ecd;
    uint16_t last_ecd;
    int16_t speed_rpm;
    int16_t feedback_current;
    uint8_t temperate;

} dji_motor_feedback_t;

typedef struct
{
    int16_t current_set;

} dji_motor_ctrpara_t;

typedef struct
{
    dji_motor_ctrpara_t dji_motor_ctrpara;
    dji_motor_feedback_t dji_motor_feedback;
    float x; // m
    float v; // rad/s
    float v_fliter;
    int count;
} dj_motor_state_t;
extern dj_motor_state_t dj_motor_state[2];
void dj_motor_send_current(FDCAN_HandleTypeDef *hcan, uint16_t can_id, int16_t current1, int16_t current2, int16_t current3, int16_t current4);
#endif