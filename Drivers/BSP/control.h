#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"

/* 运行模式 */
#define CTRL_MODE_TUNE 0  /* 仅速度环调参（上位机直接设速度环目标） */
#define CTRL_MODE_TRACK 1 /* 循迹：固定基础前进 PWM + 线路/角度差分 + 速度环 */
#define CTRL_MODE_POS 2   /* 位置 + 循迹 + 速度环 (位置环在 PWM 域输出基础 PWM) */

void Control_Cascade_Outer_10ms(void);
void Control_Speed_Inner_5ms(void);

// 0=调参模式 1=循迹模式(外/内环生效) 2=位置模式(可选)
void Control_SetMode(uint8_t mode);
uint8_t Control_GetMode(void);
void Control_Init(void);
void Control_SetMode(uint8_t mode);
uint8_t Control_GetMode(void);
void Control_SetCruisePWM(uint16_t pwm);
void Control_SetPositionTargetPulses(int32_t pulses);
void Control_SetPositionTargetMeters(float meters);
float Control_GetPositionTargetMeters(void);
int32_t Control_GetPositionTargetPulses(void);
uint8_t Control_IsPositionDone(void);
void Control_SetAlpha(float alpha_mix);
void Control_LockYawToCurrent(void);
void Control_SetYawTarget(float yaw_deg);
void Control_EnableYawAdapt(uint8_t en);
void Control_SetLine2YawGain(float k_deg_per_step);
void Control_SetPosTolerancePulses(int32_t tol);
void Control_SetAccelLimitPWM(uint16_t acc_pwm_step);
void Control_SetDiffLimit(uint16_t diff_limit_pwm);
void Control_SetBrakeDecelPWM(uint16_t dv_max_per_10ms);
int16_t Control_GetLastOutputLeft(void);
int16_t Control_GetLastOutputRight(void);
float Control_GetDistanceMeters(void);

#endif
