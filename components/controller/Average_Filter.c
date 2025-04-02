#include "Average_Filter.h"

void Average_Filter_init(Average_Filter_t *Filter, uint8_t filter_num)
{
	for (uint8_t i = 0; i < 10; ++i)
		Filter->data_buffer[i] = 0;

	Filter->filter_num = filter_num;
	Filter->output = 0;
}

// __attribute__((section("ccmram")))
fp32 Average_Filter_calc(Average_Filter_t *Filter, fp32 input)
{
	if (Filter->filter_num == 0)
		return 0;
	Filter->output = 0;
	for (uint8_t i = 0; i < Filter->filter_num - 1; ++i)
	{
		Filter->data_buffer[i] = Filter->data_buffer[i + 1];
		Filter->output += Filter->data_buffer[i];
	}
	Filter->data_buffer[Filter->filter_num - 1] = input;
	Filter->output += input;
	Filter->output /= Filter->filter_num;
	return Filter->output;
}
