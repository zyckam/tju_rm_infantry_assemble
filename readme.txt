继续使用cubemx生成驱动后，需要:
1. 手动添加DSP库,将cmake-version手动降级；
2. 将FreeRTOSConfig.h中打开vTaskDelayUntil和configGENERATE_RUN_TIME_STATS;
3. 注释掉stm32h7xx_it.c中的USART5_IRQHandler;
4. 使用unitree电机时,把stm32h7xx_it.c中的USART2_IRQHandler和USART3_IRQHandler注释;
5. 使用裁判系统时，  不要  把stm32h7xx_it.c中的USART1_IRQHandler注释;
6. 改大堆栈大小#define configTOTAL_HEAP_SIZE ((size_t)25600)
7. 在FreeRTOS.h中#define INCLUDE_uxTaskGetStackHighWaterMark 1
   vTakList需要打开configUSE_TRACE_FACILITY 1  configUSE_STATS_FORMATTING_FUNCTIONS 1
