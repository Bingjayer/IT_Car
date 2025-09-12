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
#include "imu_jy61p.h"
#include "line_sensor.h"
#include <semphr.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// 任务堆栈与优先级
#define STACK_DEFAULT 128
#define STACK_COMM 512
#define STACK_TUNE 512
#define STACK_OUTER 256
#define STACK_SPEED 256
#define STACK_OLED 512
#define STACK_MODE 128

#define PRIO_DEFAULT osPriorityBelowNormal
#define PRIO_COMM osPriorityAboveNormal
#define PRIO_TUNE osPriorityAboveNormal
#define PRIO_OUTER osPriorityAboveNormal
#define PRIO_SPEED osPriorityAboveNormal
#define PRIO_OLED osPriorityAboveNormal
#define PRIO_MODE osPriorityHigh

// 事件组位定义
#define BIT_TUNE 0x01
#define BIT_CONTROL 0x02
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
static osThreadId oledTaskHandle;
static osThreadId modeTaskHandle;

SemaphoreHandle_t xMutexPID;        // PID 参数互斥锁
EventGroupHandle_t xEventGroupMode; // 模式事件组

/* USER CODE END Variables */
osThreadId defaultTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void PidTuneTask(void const *argument); // PID调试任务
static void OuterTask(void const *argument);   // 外+中环控制任务
static void SpeedTask(void const *argument);   // 速度环控制任务
static void CommTask(void const *argument);    // 通信任务
static void OledTask(void const *argument);    // OLED显示任务
static void ModeTask(void const *argument);    // 模式选择任务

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
  xEventGroupMode = xEventGroupCreate();
  if (xEventGroupMode == NULL)
  {
    // 创建失败，处理错误
    Error_Handler();
  }
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  xMutexPID = xSemaphoreCreateMutex(); // 创建互斥锁
  if (xMutexPID == NULL)
  {
    Error_Handler();
  }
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
  if (defaultTaskHandle == NULL)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */

  // PID 调参任务（仅模式0活动）
  osThreadDef(pidTuneTask, PidTuneTask, PRIO_TUNE, 0, STACK_TUNE);
  pidTuneTaskHandle = osThreadCreate(osThread(pidTuneTask), NULL);
  if (pidTuneTaskHandle == NULL)
  {
    Error_Handler();
  }
  // 串级外环（10ms）
  osThreadDef(outerTask, OuterTask, PRIO_OUTER, 0, STACK_OUTER);
  outerTaskHandle = osThreadCreate(osThread(outerTask), NULL);
  if (outerTaskHandle == NULL)
  {
    Error_Handler();
  }
  // 串级内环（10ms）
  osThreadDef(speedTask, SpeedTask, PRIO_SPEED, 0, STACK_SPEED);
  speedTaskHandle = osThreadCreate(osThread(speedTask), NULL);
  if (speedTaskHandle == NULL)
  {
    Error_Handler();
  }

  // 通信任务，解析接收协议，周期回传数据
  osThreadDef(commTask, CommTask, PRIO_COMM, 0, STACK_COMM);
  commTaskHandle = osThreadCreate(osThread(commTask), NULL);
  if (commTaskHandle == NULL)
  {
    Error_Handler();
  }

  // OLED 显示任务（状态/调试）
  osThreadDef(oledTask, OledTask, PRIO_OLED, 0, STACK_OLED);
  oledTaskHandle = osThreadCreate(osThread(oledTask), NULL);
  if (oledTaskHandle == NULL)
  {
    Error_Handler();
  }

  // 模式监管任务（挂起/恢复其他任务）
  osThreadDef(modeTask, ModeTask, PRIO_MODE, 0, STACK_MODE);
  modeTaskHandle = osThreadCreate(osThread(modeTask), NULL);
  if (modeTaskHandle == NULL)
  {
    Error_Handler();
  }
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
    osDelay(1000);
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
    // 等待 TUNE 事件
    EventBits_t bits = xEventGroupWaitBits(xEventGroupMode, BIT_TUNE, pdFALSE, pdFALSE, portMAX_DELAY);
    if (bits & BIT_TUNE)
    {
      // 解析协议
      receiving_process();
      // 使用 Mutex 保护 PID 更新
      if (xSemaphoreTake(xMutexPID, portMAX_DELAY) == pdTRUE)
      {
        float feedback_L = (float)Encoder_GetLeftDelta();
        float feedback_R = (float)Encoder_GetRightDelta();
        PID_Ctrl_Update(feedback_L, feedback_R);

        int16_t pwm_L = pid_get_left_signed_pwm();
        int16_t pwm_R = pid_get_right_signed_pwm();
        Motor_SetSignedPWM(pwm_L, pwm_R);
        xSemaphoreGive(xMutexPID);
      }

      if (++send_counter >= 1) // 每10ms发送一次数据
      {
        send_counter = 0;
        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE) == SET) // 确保上次发送完成
        {
          // 发送左轮数据到通道1
          int32_t data_L = (int32_t)Encoder_GetLeftDelta();
          set_computer_value(SEND_FACT_CMD, CURVES_CH1, &data_L, 1);

          // 发送右轮数据到通道2
          int32_t data_R = (int32_t)Encoder_GetRightDelta();
          set_computer_value(SEND_FACT_CMD, CURVES_CH2, &data_R, 1);
        }
      }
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
    EventBits_t bits = xEventGroupWaitBits(xEventGroupMode, BIT_CONTROL, pdFALSE, pdFALSE, pdMS_TO_TICKS(100));
    if (bits & BIT_CONTROL)
    {
      Control_Cascade_Outer_10ms();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

static void SpeedTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    EventBits_t bits = xEventGroupWaitBits(xEventGroupMode, BIT_CONTROL, pdFALSE, pdFALSE, pdMS_TO_TICKS(100));
    if (bits & BIT_CONTROL)
    {
      // 添加小延迟，确保 OuterTask 先运行（依赖关系）
      vTaskDelay(pdMS_TO_TICKS(4)); // 4ms延迟，等待 OuterTask 更新变量
      Control_Speed_Inner_10ms();
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

static void CommTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  uint32_t send_cnt = 0;
  for (;;)
  {
    if (++send_cnt >= 1)
    { // 10ms
      send_cnt = 0;

      EventBits_t bits = xEventGroupWaitBits(xEventGroupMode, BIT_CONTROL, pdFALSE, pdFALSE, pdMS_TO_TICKS(50));
      if (bits & BIT_CONTROL)
      {
        // 解析协议
        receiving_process();

        if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE) == SET) // 确保上次发送完成,非阻塞检查
        {
          // 串级模式：发送左右目标与反馈
          int32_t tgtL = (int32_t)(pid_get_left_target());
          int32_t tgtR = (int32_t)(pid_get_right_target());
          set_computer_value(SEND_TARGET_CMD, CURVES_CH1, &tgtL, 1);
          set_computer_value(SEND_TARGET_CMD, CURVES_CH2, &tgtR, 1);

          int32_t fbL = (int32_t)Encoder_GetLeftDelta();
          int32_t fbR = (int32_t)Encoder_GetRightDelta();
          set_computer_value(SEND_FACT_CMD, CURVES_CH1, &fbL, 1);
          set_computer_value(SEND_FACT_CMD, CURVES_CH2, &fbR, 1);
        }
      }
    }
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

static void OledTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  char line[16];
  for (;;)
  {
    uint8_t mode = Control_GetMode();
    int16_t outL = pid_get_left_signed_pwm();
    int16_t outR = pid_get_right_signed_pwm();
    float dist = Control_GetDistanceMeters();
    // 限制输出
    if (outL > (int16_t)PWM_MAX)
      outL = (int16_t)PWM_MAX;
    if (outL < -(int16_t)PWM_MAX)
      outL = -(int16_t)PWM_MAX;
    if (outR > (int16_t)PWM_MAX)
      outR = (int16_t)PWM_MAX;
    if (outR < -(int16_t)PWM_MAX)
      outR = -(int16_t)PWM_MAX;

    IMUState_t imu;
    IMU_Get(&imu);
    LineSensor_t ls;
    LineSensor_Get(&ls);

    snprintf(line, sizeof(line), "M:%u D:%.2f ", mode, dist);
    OLED_ShowString(0, 0, line, 16, 0);
    snprintf(line, sizeof(line), "L:%4d R:%4d ", outL, outR);
    OLED_ShowString(0, 2, line, 16, 0);

    if (mode == CTRL_MODE_TUNE)
    {
      OLED_ShowString(0, 4, "TUNE SPD  ", 16, 0); // 调参模式
    }
    else if (mode == CTRL_MODE_TRACK)
    {
      OLED_ShowString(0, 4, "TRACKING  ", 16, 0); // 循迹模式
    }
    else
    {
      OLED_ShowString(0, 4, Control_IsPositionDone() ? "POS RUN " : "POS DONE ", 16, 0); // 位置+循迹模式
    }

    snprintf(line, sizeof(line), "Y:%.1f P:%.1f ", imu.yaw, imu.pitch);
    OLED_ShowString(0, 6, line, 12, 0);
    snprintf(line, sizeof(line), "R:%.1f E:%.1f ", imu.roll, ls.line_error);
    OLED_ShowString(0, 7, line, 12, 0);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(50));
  }
}

static void ModeTask(void const *argument)
{
  uint8_t lastMode = 0xFF;
  TickType_t last = xTaskGetTickCount(); // 记录上次任务运行时间
  for (;;)
  {
    uint8_t m = Control_GetMode();
    if (m != lastMode)
    {
      vTaskDelay(pdMS_TO_TICKS(100)); // 消抖
      Control_SetMode(m);             // 切换模式时复位控制器
      if (m == CTRL_MODE_TUNE)
      {
        xEventGroupSetBits(xEventGroupMode, BIT_TUNE);      // 设置 TUNE 事件
        xEventGroupClearBits(xEventGroupMode, BIT_CONTROL); // 清除 CONTROL 事件
      }
      else
      {
        xEventGroupSetBits(xEventGroupMode, BIT_CONTROL); // 设置 CONTROL 事件
        xEventGroupClearBits(xEventGroupMode, BIT_TUNE);  // 清除 TUNE 事件
      }
      lastMode = m;
      // 强制任务切换，确保事件立即生效
      taskYIELD();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

/* USER CODE END Application */
