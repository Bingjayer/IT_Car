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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// 任务堆栈与优先级
#define STACK_DEFAULT 128
#define STACK_COMM 256
#define STACK_TUNE 256
#define STACK_OUTER 256
#define STACK_SPEED 256
#define STACK_OLED 256
#define STACK_MODE 128

#define PRIO_DEFAULT osPriorityNormal
#define PRIO_COMM osPriorityNormal
#define PRIO_TUNE osPriorityNormal
#define PRIO_OUTER osPriorityAboveNormal
#define PRIO_SPEED osPriorityHigh
#define PRIO_OLED osPriorityNormal
#define PRIO_MODE osPriorityNormal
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

void StartDefaultTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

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

  // PID 调参任务（仅模式0活动）
  osThreadDef(pidTuneTask, PidTuneTask, PRIO_TUNE, 0, STACK_TUNE);
  pidTuneTaskHandle = osThreadCreate(osThread(pidTuneTask), NULL);

  // 串级外环（10ms）
  osThreadDef(outerTask, OuterTask, PRIO_OUTER, 0, STACK_OUTER);
  outerTaskHandle = osThreadCreate(osThread(outerTask), NULL);

  // 串级内环（5ms）
  osThreadDef(speedTask, SpeedTask, PRIO_SPEED, 0, STACK_SPEED);
  speedTaskHandle = osThreadCreate(osThread(speedTask), NULL);

  // 通信任务，解析接收协议，周期回传数据
  osThreadDef(commTask, CommTask, PRIO_COMM, 0, STACK_COMM);
  commTaskHandle = osThreadCreate(osThread(commTask), NULL);

  // OLED 显示任务（状态/调试）
  osThreadDef(oledTask, OledTask, PRIO_OLED, 0, STACK_OLED);
  oledTaskHandle = osThreadCreate(osThread(oledTask), NULL);

  // 模式监管任务（挂起/恢复其他任务）
  osThreadDef(modeTask, ModeTask, PRIO_MODE, 0, STACK_MODE);
  modeTaskHandle = osThreadCreate(osThread(modeTask), NULL);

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

    // 解析协议
    receiving_process();

    float feedback_L = (float)Encoder_GetLeftDelta();
    float feedback_R = (float)Encoder_GetRightDelta();
    PID_Ctrl_Update(feedback_L, feedback_R);

    int16_t pwm_L = pid_get_left_signed_pwm();
    int16_t pwm_R = pid_get_right_signed_pwm();
    Motor_SetSignedPWM(pwm_L, pwm_R);

    if (++send_counter >= 1) // 每10ms发送一次数据
    {
      send_counter = 0;
      // 发送左轮数据到通道1
      int32_t data_L = (int32_t)feedback_L;
      set_computer_value(SEND_FACT_CMD, CURVES_CH1, &data_L, 1);

      // 发送右轮数据到通道2
      int32_t data_R = (int32_t)feedback_R;
      set_computer_value(SEND_FACT_CMD, CURVES_CH2, &data_R, 1);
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
    Control_Cascade_Outer_10ms();
    vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
  }
}

static void SpeedTask(void const *argument)
{
  TickType_t last = xTaskGetTickCount();
  for (;;)
  {
    Control_Speed_Inner_10ms();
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

      if (Control_GetMode() != CTRL_MODE_TUNE)
      {
        // 解析协议
        receiving_process();

        // 串级模式：发送左右目标与反馈(PWM值)
        int32_t tgtL = (int32_t)Control_GetLastOutputLeft();
        int32_t tgtR = (int32_t)Control_GetLastOutputRight();
        set_computer_value(SEND_TARGET_CMD, CURVES_CH1, &tgtL, 1);
        set_computer_value(SEND_TARGET_CMD, CURVES_CH2, &tgtR, 1);

        int32_t fbL = (int32_t)pid_get_left_feedback();
        int32_t fbR = (int32_t)pid_get_right_feedback();
        set_computer_value(SEND_FACT_CMD, CURVES_CH1, &fbL, 1);
        set_computer_value(SEND_FACT_CMD, CURVES_CH2, &fbR, 1);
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
      OLED_ShowString(0, 4, Control_IsPositionDone() ? "POS DONE  " : "POS RUN  ", 16, 0); // 位置+循迹模式
    }

    snprintf(line, sizeof(line), "Y:%.1f P:%.1f ", imu.yaw, imu.pitch);
    OLED_ShowString(0, 6, line, 12, 0);
    snprintf(line, sizeof(line), "R:%.1f E:%.1f", imu.roll, ls.line_error);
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
      if (m == CTRL_MODE_TUNE)
      {
        vTaskResume(pidTuneTaskHandle); // 恢复调参任务
        vTaskSuspend(outerTaskHandle);  // 挂起外环任务
        vTaskSuspend(speedTaskHandle);  // 挂起速度任务
      }
      else
      {
        vTaskResume(outerTaskHandle);    // 恢复外环任务
        vTaskResume(speedTaskHandle);    // 恢复速度任务
        vTaskSuspend(pidTuneTaskHandle); // 挂起调参任务
      }
      lastMode = m;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

/* USER CODE END Application */
