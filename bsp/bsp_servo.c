#include "bsp_servo.h"
#include "main.h"

extern TIM_HandleTypeDef htim8;

void servo_pwm_reset(void)
{
	
	   __HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_1, LEFT_MOMENTUM_WHEEL_BRAKE);	
	   __HAL_TIM_SetCompare(&htim8, TIM_CHANNEL_2, RIGHT_MOMENTUM_WHEEL_BRAKE);

}
