#ifndef FDCAN_TRANSFER_H
#define FDCAN_TRANSFER_H
#include "struct_typedef.h"
#include "stdint.h"
// Your code goes here
void fdcan_transfer_cmd(void *data, uint8_t data_length, uint8_t data_type);
#endif // RC_TRANSFER_H