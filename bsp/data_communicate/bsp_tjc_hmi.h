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
    // HMI_OFFLINE_ID = 0X01,
    CAP_ON_OFF = 0X02,
    REMAKE_ = 0X03,
    HELM_CALI = 0X04,
    JOINT_CALI = 0X05,
    YAW_CALI = 0X06,
} hmi_type_id_e;
typedef enum
{
    HMI_OFFLINE_LEN = 0X08,
} hmi_type_len_e;

#endif // BSP_TJC_HMI_H
