#include "PID.h"
#include <math.h>

#define PID_PWM_MAX 1000.0f
#define PID_INTEGRAL_LIMIT 100.0f // 限制积分项的最大值
#define PID_DEADBAND 0.0f         // 可设置死区

static PIDController pid_left;  // 左轮 PID 控制器
static PIDController pid_right; // 右轮 PID 控制器

static PIDController pid_line;  // 线路跟踪 PID 控制器
static PIDController pid_angle; // 角度控制 PID 控制器
static PIDController pid_pos;   // 位置控制 PID 控制器

static inline void PID_Compute(PIDController *pid)
{
    pid->error = pid->target - pid->feedback; // 计算误差

    // 死区
    if (fabsf(pid->error) < PID_DEADBAND)
    {
        pid->error = 0;
    }

    // 积分
    pid->integral += pid->error;
    if (pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    else if (pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;

    float derivative = pid->error - pid->last_error;
    pid->last_error = pid->error;

    pid->output_raw = pid->Kp * pid->error + pid->Ki * pid->integral + pid->Kd * derivative;

    if (pid->output_raw > 0)
    {
        pid->dir = 1;
    }
    else if (pid->output_raw < 0)
    {
        pid->dir = -1;
    }
    else
    {
        pid->dir = 0;
    }

    float mag = fabsf(pid->output_raw);
    if (mag > PID_PWM_MAX)
    {
        mag = PID_PWM_MAX;
    }

    pid->pwm = (int16_t)(mag + 0.5f);
}

static inline void PID_Compute_Simple(PIDController *pid)
{
    pid->error = pid->target - pid->feedback;
    pid->integral += pid->error;
    if (pid->integral > pid->integral_limit)
        pid->integral = pid->integral_limit;
    else if (pid->integral < -pid->integral_limit)
        pid->integral = -pid->integral_limit;
    float der = pid->error - pid->last_error;
    pid->last_error = pid->error;
    pid->output_raw = pid->Kp * pid->error + pid->Ki * pid->integral + pid->Kd * der;
}

float PID_Line_Update(float ref, float fdb)
{
    pid_line.target = ref;
    pid_line.feedback = fdb;
    PID_Compute_Simple(&pid_line);
    return pid_line.output_raw;
}

float PID_Angle_Update(float ref, float fdb)
{
    // 角度控制，假设 ref 是目标角度，fdb 是当前角度
    float e = ref - fdb;
    if (e > 180)
        e -= 360;
    else if (e < -180)
        e += 360;
    pid_angle.target = 0;
    pid_angle.feedback = -e;
    PID_Compute_Simple(&pid_angle);
    return pid_angle.output_raw;
}

float PID_Pos_Update(float ref, float fdb)
{
    pid_pos.target = ref;
    pid_pos.feedback = fdb;
    PID_Compute_Simple(&pid_pos);
    return pid_pos.output_raw;
}

void PID_Init(void)
{
    pid_left.Kp = 0.6f;
    pid_left.Ki = 0.15f;
    pid_left.Kd = 0.0f;
    pid_right = pid_left;
    pid_left.integral_limit = PID_INTEGRAL_LIMIT;
    pid_right.integral_limit = PID_INTEGRAL_LIMIT;

    pid_line.Kp = 40;
    pid_line.Ki = 0;
    pid_line.Kd = 2;
    pid_line.integral_limit = 0;

    pid_angle.Kp = 3;
    pid_angle.Ki = 0;
    pid_angle.Kd = 0.1f;
    pid_angle.integral_limit = 50;

    pid_pos.Kp = 1.2f;
    pid_pos.Ki = 0.05f;
    pid_pos.Kd = 0;
    pid_pos.integral_limit = 200;
}

void PID_Reset(void)
{
    pid_left.integral = 0.0f;
    pid_left.last_error = 0.0f;
    pid_right.integral = 0.0f;
    pid_right.last_error = 0.0f;
}

void PID_Ctrl_Update(float fb_left, float fb_right)
{
    pid_left.feedback = fb_left;
    pid_right.feedback = fb_right;

    PID_Compute(&pid_left);
    PID_Compute(&pid_right);
}

void set_p_i_d_left(float p, float i, float d)
{
    pid_left.Kp = p;
    pid_left.Ki = i;
    pid_left.Kd = d;
}

void set_p_i_d_right(float p, float i, float d)
{
    pid_right.Kp = p;
    pid_right.Ki = i;
    pid_right.Kd = d;
}

void set_pid_target_left(int32_t target)
{
    pid_left.target = (float)target;
}

void set_pid_target_right(int32_t target)
{
    pid_right.target = (float)target;
}

float pid_get_left_target(void)
{
    return pid_left.target;
}

float pid_get_left_feedback(void)
{
    return pid_left.feedback;
}

int16_t pid_get_left_pwm(void)
{
    return pid_left.pwm;
}

float pid_get_right_target(void)
{
    return pid_right.target;
}

float pid_get_right_feedback(void)
{
    return pid_right.feedback;
}

int16_t pid_get_right_pwm(void)
{
    return pid_right.pwm;
}

int16_t pid_get_left_signed_pwm(void)
{
    // 假设 pid_left.output_raw 保存带符号输出 (-1000~1000)
    return (int16_t)pid_left.output_raw;
}
int16_t pid_get_right_signed_pwm(void)
{
    return (int16_t)pid_right.output_raw;
}
