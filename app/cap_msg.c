#include "cap_msg.h"
#include "bsp_fdcan.h"
#include "main_task.h"
void get_Newcap_measure(cap_recv_msg_t *newcap_msg, uint8_t rx_data[8])
{
    newcap_msg->cap_power = (float)(rx_data[0] << 8 | rx_data[1]) / 100 - 250;
    newcap_msg->chassis_power = (float)(rx_data[2] << 8 | rx_data[3]) / 100;
    newcap_msg->cap_vot = (float)(rx_data[4] << 8 | rx_data[5]) / 100;
    newcap_msg->error_flag = rx_data[6];
    newcap_msg->cap_low_flag = rx_data[7];
}

/*串口的结构体和CAN的不一样，注意*/

void CAN_cmd_cap(cap_send_msg_t *cap_msg)
{
    // cap_msg->cap_send[0] = (uint16_t)(power_ctrl.chassis_power * 100) >> 8;
    // cap_msg->cap_send[1] = (uint16_t)(power_ctrl.chassis_power * 100);
    // cap_msg->cap_send[2] = (uint8_t)power_ctrl.chassis_power_limit;
    // cap_msg->cap_send[3] = (uint8_t)power_ctrl.chassis_power_buffer;
    // cap_msg->cap_send[4] = power_ctrl.chassis_power_buffer_limit;

    cap_msg->cap_send[0] = 0;
    cap_msg->cap_send[1] = 0;
    cap_msg->cap_send[2] = acv.hardware_set.power_limit;
    cap_msg->cap_send[3] = acv.hardware_set.power_buffer;
    cap_msg->cap_send[4] = 60;
    cap_msg->cap_send[5] = cap_msg->use_cap;      // 置1使用电容、并进行充放电;置0不使用电容、相当于物理上去掉电容
    cap_msg->cap_send[6] = cap_msg->kill_myself;  // 置1底盘断电、之后自动上电
    cap_msg->cap_send[7] = cap_msg->cap_speed_up; // 置1增大放电功率、电容低于21.5V后电容不响应，建议不飞坡时置0
    bsp_fdcan_send(FDCAN2_DEV, cap_msg->can_send_id, cap_msg->cap_send, 8);
}
