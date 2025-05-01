#include "dm_motor.h"
#include "arm_math.h"
#include "fdcan_task.h"
#if defined(DM_8009P_USED)
dm_motor_state_t dm_motor_state[2 + 4];
#elif defined(GO_8010_USED)
dm_motor_state_t dm_motor_state[2];
#endif
float Hex_To_Float(uint32_t *Byte, int num)
{
    return *((float *)Byte);
}

uint32_t FloatTohex(float HEX)
{
    return *(uint32_t *)&HEX;
}

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void dm4310_fbdata(dm_motor_feedback_t *motor, uint8_t *rx_data, uint32_t data_len)
{
    if (data_len == FDCAN_DLC_BYTES_8)
    {
        motor->id = (rx_data[0]) & 0x0F;
        motor->state = (rx_data[0]) >> 4;
        motor->p_int = (rx_data[1] << 8) | rx_data[2];
        motor->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
        motor->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
        motor->pos = uint_to_float(motor->p_int, P_MIN_4310, P_MAX_4310, 16);
        motor->vel = uint_to_float(motor->v_int, V_MIN_4310, V_MAX_4310, 12);
        motor->tor = uint_to_float(motor->t_int, T_MIN_4310, T_MAX_4310, 12);
        motor->Tmos = (float)(rx_data[6]);
        motor->Tcoil = (float)(rx_data[7]);
        motor->rec_count++;
    }
}

void dm8009_fbdata(dm_motor_feedback_t *motor, uint8_t *rx_data, uint32_t data_len)
{
    if (data_len == FDCAN_DLC_BYTES_8)
    {
        motor->id = (rx_data[0]) & 0x0F;
        motor->state = (rx_data[0]) >> 4;
        motor->p_int = (rx_data[1] << 8) | rx_data[2];
        motor->v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
        motor->t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
        motor->pos = uint_to_float(motor->p_int, P_MIN_4310, P_MAX_4310, 16);
        motor->vel = uint_to_float(motor->v_int, V_MIN_4310, V_MAX_4310, 12);
        motor->tor = uint_to_float(motor->t_int, T_MIN_4310, T_MAX_4310, 12);
        motor->Tmos = (float)(rx_data[6]);
        motor->Tcoil = (float)(rx_data[7]);
        motor->rec_count++;
    }
}
void dm_enable_motor_mode(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;

    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFC;

    canx_send_data(hcan, id, data, 8);
}

void dm_save_motor_zero(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;

    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFE;

    canx_send_data(hcan, id, data, 8);
}

void dm_disable_motor_mode(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;

    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFD;

    canx_send_data(hcan, id, data, 8);
}

void dm_mit_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq)
{
    uint8_t data[8];
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id + MIT_MODE;

    pos_tmp = float_to_uint(pos, P_MIN_4310, P_MAX_4310, 16);
    vel_tmp = float_to_uint(vel, V_MIN_4310, V_MAX_4310, 12);
    kp_tmp = float_to_uint(kp, KP_MIN_4310, KP_MAX_4310, 12);
    kd_tmp = float_to_uint(kd, KD_MIN_4310, KD_MAX_4310, 12);
    tor_tmp = float_to_uint(torq, T_MIN_4310, T_MAX_4310, 12);

    data[0] = (pos_tmp >> 8);
    data[1] = pos_tmp;
    data[2] = (vel_tmp >> 4);
    data[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
    data[4] = kp_tmp;
    data[5] = (kd_tmp >> 4);
    data[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
    data[7] = tor_tmp;

    canx_send_data(hcan, id, data, 8);
}

void dm_pos_speed_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float pos, float vel)
{
    uint16_t id;
    uint8_t *pbuf, *vbuf;
    uint8_t data[8];

    id = motor_id + POS_MODE;
    pbuf = (uint8_t *)&pos;
    vbuf = (uint8_t *)&vel;

    data[0] = *pbuf;
    data[1] = *(pbuf + 1);
    data[2] = *(pbuf + 2);
    data[3] = *(pbuf + 3);

    data[4] = *vbuf;
    data[5] = *(vbuf + 1);
    data[6] = *(vbuf + 2);
    data[7] = *(vbuf + 3);

    canx_send_data(hcan, id, data, 8);
}

void dm_speed_ctrl(FDCAN_HandleTypeDef *hcan, uint16_t motor_id, float vel)
{
    uint16_t id;
    uint8_t *vbuf;
    uint8_t data[4];

    id = motor_id + SPEED_MODE;
    vbuf = (uint8_t *)&vel;

    data[0] = *vbuf;
    data[1] = *(vbuf + 1);
    data[2] = *(vbuf + 2);
    data[3] = *(vbuf + 3);

    canx_send_data(hcan, id, data, 4);
}

/*only dm*/
uint8_t canx_send_data(FDCAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef TxHeader;

    TxHeader.Identifier = id;
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    if (len <= 8)
    {
        TxHeader.DataLength = FDCAN_DLC_BYTES_8;
    }
    else
    {
        return 0;
    }
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0;
    switch (id)
    {

    case REC_DM_LEFT:
        dm_motor_state[0].dm_motor_ctrpara.send_count++;
        break;
    case REC_DM_RIGHT:
        dm_motor_state[1].dm_motor_ctrpara.send_count++;
        break;
#if defined(DM_8009P_USED)
    case SED_DM_8009P_1:
        dm_motor_state[2].dm_motor_ctrpara.send_count++;
        break;
    case SED_DM_8009P_2:
        dm_motor_state[3].dm_motor_ctrpara.send_count++;
        break;
    case SED_DM_8009P_3:
        dm_motor_state[4].dm_motor_ctrpara.send_count++;
        break;
    case SED_DM_8009P_4:
        dm_motor_state[5].dm_motor_ctrpara.send_count++;
        break;
#endif
    default:
        break;
    }
    HAL_FDCAN_AddMessageToTxFifoQ(hcan, &TxHeader, data);
    return 0;
}