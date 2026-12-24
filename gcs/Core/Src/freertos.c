/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "app_chassis_task.h"
#include "usart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
#include "v7_config.h"
#include "v7_radar.h"
#include "v7_usb_radar.h"
#include "usb_otg.h"
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 768 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for PoseTask */
osThreadId_t PoseTaskHandle;
const osThreadAttr_t PoseTask_attributes = {
  .name = "PoseTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for NavTask */
osThreadId_t NavTaskHandle;
const osThreadAttr_t NavTask_attributes = {
  .name = "NavTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MapTask */
osThreadId_t MapTaskHandle;
const osThreadAttr_t MapTask_attributes = {
  .name = "MapTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for TowerTask */
osThreadId_t TowerTaskHandle;
const osThreadAttr_t TowerTask_attributes = {
  .name = "TowerTask",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal1,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void PoseTaskEntry(void *argument);
void NavTaskEntry(void *argument);
void MapTaskEntry(void *argument);
extern void TowerTaskEntry(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
#if V7_USB_RADAR_BENCH
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);
  return;
#else
  MotorUart_Init();
#endif

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
#if V7_OPS_CALIBRATION
  /* No task capable of autonomous motion is started in hand-push mode. */
  PoseTaskHandle = osThreadNew(PoseTaskEntry, NULL, &PoseTask_attributes);
  NavTaskHandle = osThreadNew(NavTaskEntry, NULL, &NavTask_attributes);
#elif V7_RADAR_BENCH
  const osThreadAttr_t bench={.name="RadarBench",.stack_size=6144,.priority=osPriorityNormal};
  osThreadNew(v7_bench,NULL,&bench);
#else
  /* creation of PoseTask */
  PoseTaskHandle = osThreadNew(PoseTaskEntry, NULL, &PoseTask_attributes);

  /* creation of NavTask */
  NavTaskHandle = osThreadNew(NavTaskEntry, NULL, &NavTask_attributes);

  /* creation of MapTask */
  MapTaskHandle = osThreadNew(MapTaskEntry, NULL, &MapTask_attributes);

  /* creation of TowerTask */
  TowerTaskHandle = osThreadNew(TowerTaskEntry, NULL, &TowerTask_attributes);

  /* USB runs after the application tasks. Keep MapTask and USB at
     equal priority so the busy drive loop still services both radars. */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

#endif
  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  (void)argument;
#if !V7_USB_RADAR_BENCH
  /* MapTask signals once after TowerTask has completed startup. */
  (void)osThreadFlagsWait(V7_USB_PREPARE,osFlagsWaitAny,osWaitForever);
  MX_USB_OTG_FS_HCD_Init();
#endif
  v7_usb_radar_run();
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_PoseTaskEntry */
/**
* @brief Function implementing the PoseTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_PoseTaskEntry */
void PoseTaskEntry(void *argument)
{
  /* USER CODE BEGIN PoseTaskEntry */
  APP_PoseTask(argument);   /* 定位任务，永不返回 */
  /* USER CODE END PoseTaskEntry */
}

/* USER CODE BEGIN Header_NavTaskEntry */
/**
* @brief Function implementing the NavTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_NavTaskEntry */
void NavTaskEntry(void *argument)
{
  /* USER CODE BEGIN NavTaskEntry */
  APP_NavTask(argument);   /* 显示任务，永不返回 */
  /* USER CODE END NavTaskEntry */
}

/* USER CODE BEGIN Header_MapTaskEntry */
/**
* @brief Function implementing the MapTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_MapTaskEntry */
void MapTaskEntry(void *argument)
{
  /* USER CODE BEGIN MapTaskEntry */
  APP_MapTask(argument);   /* 跑图任务，永不返回 */
  /* USER CODE END MapTaskEntry */
}

/* USER CODE BEGIN Header_TowerTaskEntry */ /** * @brief Function implementing the TowerTask thread. * @param argument: Not used * @retval None */ /* USER CODE END Header_TowerTaskEntry */ void TowerTaskEntry(void *argument) {   /* USER CODE BEGIN TowerTaskEntry */   APP_TowerTask(argument);   /* 塔吊任务，永不返回 */   /* USER CODE END TowerTaskEntry */ }

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

