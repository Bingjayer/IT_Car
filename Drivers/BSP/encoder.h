#ifndef __ENCODER_H
#define __ENCODER_H

#include "main.h"
// --- 卡尔曼滤波结构 ---
typedef struct
{
    float v; // 估计的“10ms 脉冲增量”
    float P; // 估计协方差
    float Q; // 过程噪声
    float R; // 测量噪声
} KF_t;
void Encoder_Init(void);
void Encoder_Update_10ms(void); // 10ms调用
float Encoder_GetLeftSpeed(void);
float Encoder_GetRightSpeed(void);
int32_t Encoder_GetLeftCount(void);
int32_t Encoder_GetRightCount(void);
int32_t Encoder_GetLeftDelta(void);
int32_t Encoder_GetRightDelta(void);
void Encoder_Reset(void);

#endif
