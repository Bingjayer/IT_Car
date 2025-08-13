#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

void Motor_Init(void);
void Motor_Set(float left_norm, float right_norm);            // -1~1
void Motor_SetSignedPWM(int16_t left_pwm, int16_t right_pwm); // -1000~1000

#endif // MOTOR_H
