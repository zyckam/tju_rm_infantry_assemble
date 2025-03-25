#ifndef REFEREE_TASK_H
#define REFEREE_TASK_H
#include "main.h"

#define USART_RX_BUF_LENGHT 512
#define REFEREE_FIFO_BUF_LENGTH 1024

void referee_usart_task(void const *argument);
void USER_USART1_RxHandler(UART_HandleTypeDef *huart, uint16_t Size);
void Referee_Init(void);
#endif
