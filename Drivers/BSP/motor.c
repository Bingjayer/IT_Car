#include "motor.h"
#include "tim.h"
#include "math.h"
#include <stdio.h>
#include <stdlib.h>

static inline void set_pwm(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t val)
{
    if (val > 1000)
        val = 1000;
    __HAL_TIM_SET_COMPARE(htim, ch, val);
}

static inline void dirA(int8_t dir)
{
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, (dir >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, (dir >= 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static inline void dirB(int8_t dir)
{
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, (dir >= 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, (dir >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Init(void)
{
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    Motor_SetSignedPWM(0, 0);
}

void Motor_SetSignedPWM(int16_t left_pwm, int16_t right_pwm)
{
    if (left_pwm > 1000)
        left_pwm = 1000;
    if (left_pwm < -1000)
        left_pwm = -1000;
    if (right_pwm > 1000)
        right_pwm = 1000;
    if (right_pwm < -1000)
        right_pwm = -1000;

    dirA(left_pwm >= 0 ? 1 : -1);
    dirB(right_pwm >= 0 ? 1 : -1);

    set_pwm(&htim1, TIM_CHANNEL_1, (uint16_t)abs(left_pwm));
    set_pwm(&htim2, TIM_CHANNEL_1, (uint16_t)abs(right_pwm));
}
