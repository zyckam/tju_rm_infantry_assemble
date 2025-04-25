#include "fdcan_transfer.h"
#include "bsp_fdcan.h"
#include "fdcan_task.h"
uint8_t fdcan_transfer_buffer[64] = {0}; //!< FDCAN 发送数据缓存区
void fdcan_transfer_cmd(void *data, uint8_t data_length, uint8_t data_type)
{
    if (data == NULL || data_length == 0 || data_length > 32)
    {
        return;
    }
    if (data_type == 0) // FDCAN 数据1 (遥控器数据28bytes)
    {
        memcpy(fdcan_transfer_buffer, data, data_length);
    }
    else if (data_type == 1) // FDCAN 数据2
    {
        memcpy(&fdcan_transfer_buffer[32], data, data_length);
    }
    bsp_fdcan_send(FDCAN3_DEV, COMMUNICATE_ID, fdcan_transfer_buffer, 64);
}
