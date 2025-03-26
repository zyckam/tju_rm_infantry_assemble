#include "dji_motor.h"
#include "user_lib.h"
dj_motor_state_t dj_motor_state[2];
uint8_t chassis_can_send_data[8];
void dj_motor_send_current(FDCAN_HandleTypeDef *hcan, uint16_t can_id, int16_t current1, int16_t current2, int16_t current3, int16_t current4)
{

    FDCAN_TxHeaderTypeDef TxHeader;
    TxHeader.Identifier = can_id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;

    VAL_LIMIT(current1, -16000, 16000);
    VAL_LIMIT(current2, -16000, 16000);
    VAL_LIMIT(current3, -16000, 16000);
    VAL_LIMIT(current4, -16000, 16000);

    chassis_can_send_data[0] = current1 >> 8;
    chassis_can_send_data[1] = current1;
    chassis_can_send_data[2] = current2 >> 8;
    chassis_can_send_data[3] = current2;
    chassis_can_send_data[4] = current3 >> 8;
    chassis_can_send_data[5] = current3;
    chassis_can_send_data[6] = current4 >> 8;
    chassis_can_send_data[7] = current4;
    HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, chassis_can_send_data);
}