#include "fdcan_transfer.h"
#include "bsp_fdcan.h"
#include "fdcan_task.h"

transfer_user_t transfer_user;
uint8_t fdcan_transfer_buffer[48] = {0}; //!< FDCAN 发送数据缓存区
void fdcan_transfer_cmd(uint8_t *data, uint8_t data_length, uint8_t data_type)
{
    if (data == NULL || data_length == 0 || data_length > 32)
    {
        return;
    }

    if (data_type == RC_DATA_TRANSFER) // FDCAN 数据1 (遥控器数据28bytes)
    {
        memcpy(fdcan_transfer_buffer, data, data_length);
    }
    else if (data_type == USER_DATA_TRANSFER) // FDCAN 数据2
    {
        memcpy(&fdcan_transfer_buffer[32], (transfer_user_t *)data, data_length);
    }
    bsp_fdcan_send(FDCAN3_DEV, CHASSIS_TO_GIMBAL_ID, fdcan_transfer_buffer, 48);
}
