#ifndef Average_Filter_H
#define Average_Filter_H

#include "struct_typedef.h"
#include "stdint.h"

typedef struct
{
	uint8_t filter_num;
	fp32 data_buffer[35];
	fp32 output;
} Average_Filter_t;

extern void Average_Filter_init(Average_Filter_t *Filter, uint8_t filter_num);
extern fp32 Average_Filter_calc(Average_Filter_t *Filter, fp32 input);

#endif
