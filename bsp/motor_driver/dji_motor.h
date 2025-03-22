#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

typedef struct
{
    int ecd;
    int last_ecd;
    int speed_rpm;
    int feedback_current;
    int temperate;

} dji_motor_feedback_t;

#endif