#ifndef PID_H
#define PID_H

#include "main.h"

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
    float target;
    float feedback;
    float integral;
    float error;
    float last_error;
    float last_error2;
    float integral_limit;
    float output_raw;
    int16_t pwm;
    int8_t dir;
} PIDController;

void PID_Init(void);
void PID_Ctrl_Update(float fb_left, float fb_right);
void PID_Reset(void);
void PID_SetPwmParams(float g_speed_k);

float PID_Pos_Update(float ref, float fdb);
float PID_Angle_Update(float ref, float fdb);
float PID_Line_Update(float ref, float fdb);

void set_p_i_d_left(float p, float i, float d);
void set_p_i_d_right(float p, float i, float d);
void set_pid_target_left(int32_t target);
void set_pid_target_right(int32_t target);
void set_speed_pid_left(float kp, float ki, float kd);
void set_speed_pid_right(float kp, float ki, float kd);

float pid_get_left_target(void);
float pid_get_left_feedback(void);
int16_t pid_get_left_pwm(void);
float pid_get_right_target(void);
float pid_get_right_feedback(void);
int16_t pid_get_right_pwm(void);
int16_t pid_get_left_signed_pwm(void);
int16_t pid_get_right_signed_pwm(void);

#endif // PID_H
