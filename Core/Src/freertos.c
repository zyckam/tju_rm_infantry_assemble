/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * File Name          : freertos.c
 * Description        : Code for freertos applications
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "calculate_task.h"
#include "main_task.h"
#include "event_groups.h"
#include "ins_task.h"
#include "fdcan_task.h"
#include "bsp_dwt.h"
#include "referee_task.h"
#include "tjc_hmi_task.h"
#include "ospi_log_task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
SemaphoreHandle_t print_xSemaphore;
QueueHandle_t print_queue;
QueueHandle_t log_queue;
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
osThreadId calculateTaskHandle;
osThreadId mainTaskHandle;
osThreadId insTaskHandle;
osThreadId fdcanTaskHandle;
osThreadId refereeTaskHandle;
osThreadId hmiTaskHandle;
osThreadId spilogTaskHandle;
// EventGroupHandle_t chassis_event_group;
/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void vApplicationIdleHook(void);

/* USER CODE BEGIN 2 */
#define CPU_USAGE_CALC_TICK 100
#define CPU_USAGE_LOOP 100
float cpu_usage = 0;
static uint32_t total_count;
__weak void vApplicationIdleHook(void)
{
  uint32_t tick;
  uint32_t count;
  volatile uint32_t loop;

  if (total_count == 0)
  {
    vTaskSuspendAll();
    tick = HAL_GetTick();
    while (HAL_GetTick() - tick < CPU_USAGE_CALC_TICK)
    {
      total_count++;
      loop = 0;
      while (loop < CPU_USAGE_LOOP)
        loop++;
    }
    xTaskResumeAll();
  }

  count = 0;
  tick = HAL_GetTick();

  while (HAL_GetTick() - tick < CPU_USAGE_CALC_TICK)
  {
    count++;
    loop = 0;
    while (loop < CPU_USAGE_LOOP)
      loop++;
  }

  if (count < total_count)
  {
    count = total_count - count;
    cpu_usage = (float)(count * 100) / total_count;
  }
  else
  {
    total_count = count;
    cpu_usage = 0;
  }
}
/* USER CODE END 2 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */

  print_xSemaphore = xSemaphoreCreateMutex();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  print_queue = xQueueCreate(10, 256);
  log_queue = xQueueCreate(10, 256);
  // chassis_event_group = xEventGroupCreate();

  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  osThreadDef(fdcanTask, fdcan_task, osPriorityNormal, 0, 1024);
  fdcanTaskHandle = osThreadCreate(osThread(fdcanTask), NULL);

  osThreadDef(calculateTask, calculate_task, osPriorityAboveNormal, 0, 512);
  calculateTaskHandle = osThreadCreate(osThread(calculateTask), NULL);

  osThreadDef(mainTask, main_task, osPriorityAboveNormal, 0, 512);
  mainTaskHandle = osThreadCreate(osThread(mainTask), NULL);

  osThreadDef(insTask, ins_task, osPriorityRealtime, 0, 512);
  insTaskHandle = osThreadCreate(osThread(insTask), NULL);
  // osThreadDef(hmiTask, hmi_task, osPriorityBelowNormal, 0, 512);
  // hmiTaskHandle = osThreadCreate(osThread(hmiTask), NULL);
  osThreadDef(refereeTask, referee_usart_task, osPriorityBelowNormal, 0, 512);
  refereeTaskHandle = osThreadCreate(osThread(refereeTask), NULL);
  // osThreadDef(spilogTask, ospi_log_task, osPriorityBelowNormal, 0, 512);
  // spilogTaskHandle = osThreadCreate(osThread(spilogTask), NULL);

  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for (;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
