#ifndef TOF_SENSE_H
#define TOF_SENSE_H

#include "stdint.h"
#define TOF_ID 7
typedef struct
{
    uint8_t ID;

    float dis;                // 解包后的距离数据
    uint8_t dis_status;       // 解包后的距离状态指示
    uint16_t signal_strength; // 解包后的信号强度

} Tofsnese_can_t;

typedef struct
{
    uint8_t mode_flag : 2; // 0:主动输出模式   1:查询输出模式    2:级联模式
    uint8_t model_number : 1;
    uint8_t can_tx_buf[8];
    uint8_t can_rx_buf[8];
    uint8_t get_interval; // 采集最小间隔

    Tofsnese_can_t Tofsnese_can[8];
} tof_sense_t;

extern tof_sense_t Tof_sense;
float *get_tof_distance_point(uint8_t id);
void Tof_can_Send_Data(void);
void Tof_can_Unpack_Data(uint8_t id, uint8_t *data);
#endif