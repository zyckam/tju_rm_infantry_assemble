#ifndef REFEREE_TASK_H
#define REFEREE_TASK_H
#include "main.h"

#define USART_RX_BUF_LENGHT 512
#define REFEREE_FIFO_BUF_LENGTH 1024

void referee_usart_task(void const *argument);
void Referee_USART6_IRQHandler(void);
void Referee_Init(void);
#endif
