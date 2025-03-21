#include "tof_sense.h"
#include "bsp_fdcan.h"
tof_sense_t Tof_sense =
    {
        .mode_flag = 1,
        .model_number = 0,
        .get_interval = 50,
        .can_tx_buf = {0xff, 0xff, 0xff, TOF_ID - 1, 0xff, 0xff, 0xff, 0xff},
        .can_rx_buf = {0},
};

void Tof_can_Unpack_Data(uint8_t id, uint8_t *data)
{
    int32_t temp = 0;
    memcpy(Tof_sense.can_rx_buf, data, 8);
    temp = (int32_t)(Tof_sense.can_rx_buf[0] << 8 | Tof_sense.can_rx_buf[1] << 16 | Tof_sense.can_rx_buf[2] << 24) / 256; // 计算此帧数据距离
    Tof_sense.Tofsnese_can[id].dis = temp / 1000.0f;                                                                      // 除以1000后单位为m

    Tof_sense.Tofsnese_can[id].dis_status = Tof_sense.can_rx_buf[3];                                     // 此帧距离状态指示
    Tof_sense.Tofsnese_can[id].signal_strength = Tof_sense.can_rx_buf[4] | Tof_sense.can_rx_buf[5] << 8; // 此帧信号强度
}

float *get_tof_distance_point(uint8_t id)
{
    return &Tof_sense.Tofsnese_can[id].dis;
}
void Tof_can_Send_Data(void)
{
    bsp_fdcan_send(FDCAN3_DEV, 0x402, Tof_sense.can_tx_buf, 8);
}