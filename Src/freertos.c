/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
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
#include "INS_task.h"
#include "detect_task.h"
#include "calibrate_task.h"
#include "chassis_task.h"
#include "chassis_can_task.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
//osThreadId calibrate_tast_handle;
osThreadId chassisTaskHandle;
osThreadId detect_handle;
osThreadId imuTaskHandle;
osThreadId led_RGB_flow_handle;
osThreadId SelfCheck_handle;
osThreadId referee_usartHandle;
osThreadId UI_usartHandle;
osThreadId GimbalTaskHandle;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern uint32_t g_osRuntimeCounter;
/* USER CODE END Variables */
osThreadId testHandle;
osThreadId CPUHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void SelfCheck_Task(void const * argument);
void referee_usart_task(void const * argument);
void UI_task(void const * argument);
void gimbal_task(void const * argument);
/* USER CODE END FunctionPrototypes */

void test_task(void const * argument);
void CPUTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize );

/* Hook prototypes */
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
void configureTimerForRunTimeStats(void)
{
		g_osRuntimeCounter = 0;
}

unsigned long getRunTimeCounterValue(void)
{
		return g_osRuntimeCounter;
}
/* USER CODE END 1 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];
  
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}                   
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];
  
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize )  
{
  *ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
  *ppxTimerTaskStackBuffer = &xTimerStack[0];
  *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
  /* place for user code */
}      


/* USER CODE END GET_TIMER_TASK_MEMORY */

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
  /* definition and creation of test */
//  osThreadDef(test, test_task, osPriorityNormal, 0, 128);
//  testHandle = osThreadCreate(osThread(test), NULL);

  /* definition and creation of CPU */
//  osThreadDef(CPU, CPUTask, osPriorityIdle, 0, 256);
//  CPUHandle = osThreadCreate(osThread(CPU), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
//	osThreadDef(cali, calibrate_task, osPriorityNormal, 0, 512);
//	calibrate_tast_handle = osThreadCreate(osThread(cali), NULL);
	
	osThreadDef(ChassisTask, chassis_task, osPriorityAboveNormal, 0, 512);
	chassisTaskHandle = osThreadCreate(osThread(ChassisTask), NULL);
	
	osThreadDef(ChassisCANTask, chassis_can_task, osPriorityAboveNormal, 0, 128);
	chassisTaskHandle = osThreadCreate(osThread(ChassisCANTask), NULL);

//	osThreadDef(DETECT, detect_task, osPriorityNormal, 0, 256);
//	detect_handle = osThreadCreate(osThread(DETECT), NULL);
	
	osThreadDef(imuTask, INS_task, osPriorityRealtime, 0, 512);
	imuTaskHandle = osThreadCreate(osThread(imuTask), NULL);

//	osThreadDef(led, led_RGB_flow_task, osPriorityNormal, 0, 256);
//	led_RGB_flow_handle = osThreadCreate(osThread(led), NULL);
	
	osThreadDef(selfcheck, SelfCheck_Task, osPriorityNormal, 0, 128);
	SelfCheck_handle = osThreadCreate(osThread(selfcheck), NULL);
	
	 /* definition and creation of referee_usart */
	osThreadDef(referee_usart, referee_usart_task, osPriorityAboveNormal, 0, 256);
	referee_usartHandle = osThreadCreate(osThread(referee_usart), NULL);
	
	osThreadDef(Referee_UI_task, UI_task, osPriorityNormal, 0, 256);
	UI_usartHandle = osThreadCreate(osThread(Referee_UI_task), NULL);
	
	osThreadDef(GimbalTASK, gimbal_task, osPriorityAboveNormal, 0, 128);
	GimbalTaskHandle = osThreadCreate(osThread(GimbalTASK), NULL);
	
//	osThreadDef(REFEREE, referee_usart_task, osPriorityNormal, 0, 128);
//	referee_usart_task_handle = osThreadCreate(osThread(REFEREE), NULL);
//	
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_test_task */
/**
  * @brief  Function implementing the test thread.
  * @param  argument: Not used 
  * @retval None
  */
/* USER CODE END Header_test_task */
__weak void test_task(void const * argument)
{
  /* USER CODE BEGIN test_task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END test_task */
}

/* USER CODE BEGIN Header_CPUTask */
/**
* @brief Function implementing the CPU thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CPUTask */
void CPUTask(void const * argument)
{
  /* USER CODE BEGIN CPUTask */
  uint8_t CPU_RunInfo[400];		            //保存任务运行时间信息
  /* Infinite loop */
  for(;;)
  {
    memset(CPU_RunInfo,0,400);				//信息缓冲区清零
    
    osThreadList(CPU_RunInfo);              //获取任务运行时间信息
    
//    printf("---------------------------------------------\r\n");
//    printf("Task      Task_Status Priority  Remaining_Stack Task_No\r\n");
//    printf("%s", CPU_RunInfo);
//    printf("---------------------------------------------\r\n");

    memset(CPU_RunInfo,0,400);				//信息缓冲区清零
    
    vTaskGetRunTimeStats((char *)&CPU_RunInfo);
    
//    printf("Task       Running_Count        Utilization\r\n");
//    printf("%s", CPU_RunInfo);
//    printf("---------------------------------------------\r\n\n");

		
    osDelay(1000);
  }
  /* USER CODE END CPUTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
     
/* USER CODE END Application */
