#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"

void Encoder_Init(void);
void Encoder_Update_10ms(void); // 10ms调用
float Encoder_GetLeftSpeed(void);
float Encoder_GetRightSpeed(void);
int32_t Encoder_GetLeftCount(void);
int32_t Encoder_GetRightCount(void);
int32_t Encoder_GetLeftDelta(void);
int32_t Encoder_GetRightDelta(void);

#endif
