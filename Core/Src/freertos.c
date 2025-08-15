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
#include "control.h"
#include "PID.h"
#include "encoder.h"
#include "motor.h"
#include "protocol.h"
#include "oled.h"
#include "stdio.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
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
static osThreadId pidTuneTaskHandle;
static osThreadId outerTaskHandle;
static osThreadId speedTaskHandle;
static osThreadId commTaskHandle;

/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void PidTuneTask(void const *argument); // PID调试任务
static void OuterTask(void const *argument);
static void SpeedTask(void const *argument);
static void CommTask(void const *argument);
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize);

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
void MX_FREERTOS_Init(void)
{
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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  osThreadDef(pidTuneTask, PidTuneTask, osPriorityNormal, 0, 256);
  pidTuneTaskHandle = osThreadCreate(osThread(pidTuneTask), NULL);

  osThreadDef(outerTask, OuterTask, osPriorityAboveNormal, 0, 256);
  outerTaskHandle = osThreadCreate(osThread(outerTask), NULL);

  osThreadDef(speedTask, SpeedTask, osPriorityHigh, 0, 256);
  speedTaskHandle = osThreadCreate(osThread(speedTask), NULL);

  // 通信任务，解析协议并周期回传
  osThreadDef(commTask, CommTask, osPriorityNormal, 0, 256);
  commTaskHandle = osThreadCreate(osThread(commTask), NULL);

  /* USER CODE END RTOS_THREADS */
}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
 * @brief  Function implementing the defaultTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const *argument)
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
/**
 * @brief PID 调参任务
 * @param argument: Not used
 */
static void PidTuneTask(void const *argument)
{
  TickType_t last_tick = xTaskGetTickCount();
  uint32_t send_counter = 0;

  for (;;)
  {

    if (Control_GetMode() != 0)
    {
      vTaskDelayUntil(&last_tick, pdMS_TO_TICKS(10));
      continue; // 非调参模式时让位
    }

    receiving_process();

    float feedback_L = (float)Encoder_GetLeftDelta();
    float feedback_R = (float)Encoder_GetRightDelta();

    PID_Ctrl_Update(feedback_L, feedback_R);

    int16_t pwm_L = pid_get_left_signed_pwm();
    int16_t pwm_R = pid_get_right_signed_pwm();
    Motor_SetSignedPWM(pwm_L, pwm_R);

    send_counter++;
    if (send_counter >= 10) // 每100ms发送一次数据
    {
      send_counter = 0;
      // 发送左轮数据到通道1
      int32_t data_L = (int32_t)feedback_L;
      set_computer_value(SEND_FACT_CMD, CURVES_CH1, &data_L, 1);

      // 发送右轮数据到通道2
      int32_t data_R = (int32_t)feedback_R;
      set_computer_value(SEND_FACT_CMD, CURVES_CH2, &data_R, 1);

      char line[20];
      snprintf(line, sizeof(line), "L_PWM:%d", pwm_L);
      OLED_ShowString(0, 0, line, 16, 0);
      snprintf(line, sizeof(line), "R_PWM:%d", pwm_R);
      OLED_ShowString(0, 2, line, 16, 0);
    }

    // 固定周期10ms
    vTaskDelayUntil(&last_tick, pdMS_TO_TICKS(10));
  }
}
static void OuterTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    // 在循迹/位置模式下运行外环；调参模式下不做事
    if (Control_GetMode() != 0)
    {
      Control_Outer_10ms();
    }

    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

static void SpeedTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    if (Control_GetMode() != 0)
    {
      Control_Speed_5ms();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
  }
}

static void CommTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  uint32_t send_cnt = 0;
  for (;;)
  {
    receiving_process();

    if (++send_cnt >= 10)
    { // 100ms
      send_cnt = 0;
      // 回传左右通道
      float fL = pid_get_left_feedback();
      set_computer_value(SEND_FACT_CMD, CURVES_CH1, &fL, 1);

      float fR = pid_get_right_feedback();
      set_computer_value(SEND_FACT_CMD, CURVES_CH2, &fR, 1);
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

/* USER CODE END Application */
