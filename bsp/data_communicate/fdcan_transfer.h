#ifndef FDCAN_TRANSFER_H
#define FDCAN_TRANSFER_H
#include "struct_typedef.h"
#include "stdint.h"

// Your code goes here

typedef enum
{
    /* data */
    RC_DATA_TRANSFER = 0,
    USER_DATA_TRANSFER,
} fdcan_data_type_t;
#pragma pack(1)
typedef struct
{
    /* data */
    uint8_t gimbal_turn_flag;
} transfer_user_t;
#pragma pack()
void fdcan_transfer_cmd(uint8_t *data, uint8_t data_length, uint8_t data_type);
#endif // RC_TRANSFER_H