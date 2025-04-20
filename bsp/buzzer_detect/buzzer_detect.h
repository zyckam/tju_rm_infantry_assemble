#ifndef BUZZER_DETECT_H
#define BUZZER_DETECT_H
#include "stdint.h"
#include "fdcan_task.h"
// Your declarations and definitions go here
typedef enum
{
#if defined(DM_8009P_USED)
    DM_8009_1 = 0, // 0
    DM_8009_2,     // 1
    DM_8009_3,     // 2
    DM_8009_4,     // 3
#elif defined(GO_8010_USED)
    GO_LEFT_1 = 0, // 0
    GO_LEFT_2,     // 1
    GO_RIGHT_1,    // 2
    GO_RIGHT_2,    // 3
#endif
    DM_LEFT_1,  // 4
    DM_RIGHT_1, // 5
    DJ_LEFT_1,  // 6
    DJ_RIGHT_1, // 7

    CAP_LOSE,     // 8
    RC_LOSE,      // 9
    REFEREE_LOSE, // 10
    GIMBAL_LOSE,  // 11

    TOF_LOSS,        // 12
    NAN_EXIST,       // 13
    PERIOD_DISORDER, // 14

    DETECT_NUM,
} detect_target_t;
typedef struct
{
    uint8_t buzzer_state; // 0: off, 1: on
    union
    {
        uint32_t loss_sum; // 0: off, 1: on, 2: beep, 3: alarm
        struct
        {
            uint8_t go_left_1 : 1;
            uint8_t go_left_2 : 1;
            uint8_t go_right_1 : 1;
            uint8_t go_right_2 : 1;
            uint8_t dj_left_1 : 1;
            uint8_t dj_right_1 : 1;
            uint8_t dm_left_1 : 1;
            uint8_t dm_right_1 : 1;

            uint8_t cap_lose : 1;
            uint8_t rc_lose : 1;
            uint8_t referee_lose : 1;
            uint8_t gimbal_lose : 1;
            uint8_t tof_loss : 1;
            uint8_t nan_exist : 1;
            uint8_t period_disorder : 1;

        } detect_target;
    } detect_state_union;

    float detect_loss_time[DETECT_NUM];
    float buzzer_work_time;
    float buzzer_work_parttime;
    float loudness;
    uint32_t white_list;
} buzzer_detect_t;
extern buzzer_detect_t buzzer_detect;

void buzzer_detect_init(void);
void buzzer_warning(float dwt_dt);
#define BUZZER_DETECT(COUNT)                       \
    do                                             \
    {                                              \
        buzzer_detect.detect_loss_time[COUNT] = 0; \
    } while (0)
#endif // BUZZER_DETECT_H