#ifndef CAP_MSG_H
#define CAP_MSG_H
#include "stdint.h"
// Your code goes here
typedef struct
{
    uint8_t use_cap;
    uint8_t kill_myself;
    uint8_t cap_speed_up;

    uint8_t cap_send[8]; // 发送数据
    uint16_t can_send_id;
} cap_send_msg_t;

typedef struct
{
    float cap_power;      // 电容充放电功率，充电为正
    float chassis_power;  // 底盘实际功率
    float cap_vot;        // 电容电压
    uint8_t error_flag;   // 错误标志
    uint8_t cap_low_flag; // 电容低电压标志、不放电
} cap_recv_msg_t;

typedef struct
{
    cap_send_msg_t cap_send_msg; // 发送数据
    cap_recv_msg_t cap_recv_msg; // 接收数据
    uint32_t cap_recv_count;     // 接收时间
    float cap_recv_period;       // 接收时间
} cap_state_t;
void CAN_cmd_cap(cap_send_msg_t *cap_msg);
void get_Newcap_measure(cap_recv_msg_t *newcap_msg, uint8_t rx_data[8]);
#endif // CAP_MSG_H