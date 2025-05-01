#ifndef DM_MOTOR_H
#define DM_MOTOR_H
#include "stdint.h"
#include "fdcan.h"
#include "fdcan_task.h"
#define MIT_MODE 0x000
#define POS_MODE 0x100
#define SPEED_MODE 0x200

#define P_MIN_4310 -12.5f
#define P_MAX_4310 12.5f
#define V_MIN_4310 -30.0f
#define V_MAX_4310 30.0f
#define KP_MIN_4310 0.0f
#define KP_MAX_4310 500.0f
#define KD_MIN_4310 0.0f
#define KD_MAX_4310 5.0f
#define T_MIN_4310 -10.0f
#define T_MAX_4310 10.0f
typedef struct
{
    float kp;
    float kd;
    float pos;
    float vel;
    float t_ff;
    uint32_t send_count;
} dm_motor_ctrpara_t;

typedef struct
{
    uint16_t id;
    uint16_t mode;
    uint16_t state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float tor;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;
    uint32_t rec_count;
} dm_motor_feedback_t;

typedef struct
{
    uint8_t id;
    uint16_t mode;
    FDCAN_HandleTypeDef *hcan;
    uint8_t motor_para_enable;
    float init_pos;
    float loss_rate;
    dm_motor_ctrpara_t dm_motor_ctrpara;
    dm_motor_feedback_t dm_motor_feedback;
} dm_motor_state_t;
#if defined(DM_8009P_USED)
extern dm_motor_state_t dm_motor_state[2 + 4];
#define DM_JOINT_MOTOR_INDEX 2
#elif defined(GO_8010_USED)
extern dm_motor_state_t dm_motor_state[2];
#endif
void dm4310_fbdata(dm_motor_feedback_t *motor, uint8_t *rx_data, uint32_t data_len);
void dm8009_fbdata(dm_motor_feedback_t *motor, uint8_t *rx_data, uint32_t data_len);
void dm_enable_motor_mode(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id);
void dm_save_motor_zero(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id);
void dm_disable_motor_mode(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id);
void dm_mit_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq);
void dm_pos_speed_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel);
void dm_speed_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float vel);
uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);
#endif