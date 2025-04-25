#ifndef BSP_TJC_HMI_H
#define BSP_TJC_HMI_H
#include "stdint.h"
#include "struct_typedef.h"
// Your declarations and definitions go here

/*
HMI_OFFLINE_LEN :4. 当前离线总设备 4. 当前设备白名单



*/

typedef enum
{
    HMI_OFFLINE_ID = 0X01,
} hmi_type_id_e;
typedef enum
{
    HMI_OFFLINE_LEN = 0X08,
} hmi_type_len_e;

#pragma pack(1)
typedef struct
{
    /* data */
    uint8_t head[2]; // mcu tx:0x67, 0x67        lcd tx:0x76, 0x76
    uint8_t id;
    uint8_t len;
} hmi_xx_head_t;

typedef struct
{
    /* data */
    uint8_t end[2]; // 0xff, 0xff, 0xff
} hmi_xx_end_t;

typedef struct
{
    uint8_t data[HMI_OFFLINE_LEN]; //
} hmi_rx_offline_t;

typedef struct
{
    hmi_rx_offline_t hmi_rx_offline;

} hmi_rx_data_t;

#pragma pack()

#endif // BSP_TJC_HMI_H
