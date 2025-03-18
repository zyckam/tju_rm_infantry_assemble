#ifndef BSP_COMMUNICATE_H
#define BSP_COMMUNICATE_H
#include "struct_typedef.h"
#define RC_CAN hcan2 
#define CAP_CAN hcan1
void can_rc_send(volatile const uint8_t *sbus_buf);
void can_rc_receieve(uint8_t *rx_data,int32_t offset);
void chassis_cap_renew(void);
#endif
