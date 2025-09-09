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

static inline void PID_Compute_Incremental(PIDController *pid)
{
    float e = pid->target - pid->feedback;
    float de = e - pid->last_error;
    float dde = e - 2.0f * pid->last_error + pid->last_error2;

    float delta = pid->Kp * de + pid->Ki * e + pid->Kd * dde;

    pid->output_raw += delta; // 增量式计算

    /* 限幅 */
    if (pid->output_raw > PID_PWM_MAX)
        pid->output_raw = PID_PWM_MAX;
    if (pid->output_raw < -PID_PWM_MAX)
        pid->output_raw = -PID_PWM_MAX;

    /* 方向与 PWM 幅值 */
    pid->dir = (pid->output_raw > 0) ? 1 : (pid->output_raw < 0 ? -1 : 0);
    float mag = fabsf(pid->output_raw);
    pid->pwm = (int16_t)((mag > PID_PWM_MAX ? PID_PWM_MAX : mag) + 0.5f);

    pid->last_error2 = pid->last_error;
    pid->last_error = e;
}
static inline void PID_Compute_Position(PIDController *pid)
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
    pid_angle.target = e;
    pid_angle.feedback = 0;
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

// 如果原来在“脉冲域”调到一组参数 Kp_pulse, Ki_pulse, Kd_pulse，要迁移到“PWM 等效域”使用同样动态，需：
// Kp_pwm = Kp_pulse / g_speed_k
// Ki_pwm = Ki_pulse / g_speed_k
// Kd_pwm = Kd_pulse / g_speed_k
void PID_SetPwmParams(float g_speed_k)
{
    pid_left.Kp = pid_left.Kp / g_speed_k;
    pid_left.Ki = pid_left.Ki / g_speed_k;
    pid_left.Kd = pid_left.Kd / g_speed_k;

    pid_right.Kp = pid_right.Kp / g_speed_k;
    pid_right.Ki = pid_right.Ki / g_speed_k;
    pid_right.Kd = pid_right.Kd / g_speed_k;
}

void PID_Init(void)
{
    pid_left.Kp = 4.0f;
    pid_left.Ki = 2.0f;
    pid_left.Kd = 0.5f;
    pid_right = pid_left;
    pid_left.integral_limit = PID_INTEGRAL_LIMIT;
    pid_right.integral_limit = PID_INTEGRAL_LIMIT;

    pid_line.Kp = 2.0f;
    pid_line.Ki = 0.0f;
    pid_line.Kd = 0.2f;
    pid_line.integral_limit = 0;

    pid_angle.Kp = 3.0f;
    pid_angle.Ki = 0.0f;
    pid_angle.Kd = 0.1f;
    pid_angle.integral_limit = 50;

    pid_pos.Kp = 0.7f;
    pid_pos.Ki = 0.05f;
    pid_pos.Kd = 0.0f;
    pid_pos.integral_limit = 200;
}

void PID_Reset(void)
{
    pid_left.integral = 0.0f;
    pid_left.last_error = 0.0f;
    pid_left.last_error2 = 0;
    pid_left.output_raw = 0;

    pid_right.integral = 0.0f;
    pid_right.last_error = 0.0f;
    pid_right.last_error2 = 0;
    pid_right.output_raw = 0;

    pid_left.Kp = 4.0f;
    pid_left.Ki = 2.0f;
    pid_left.Kd = 0.5f;

    pid_right.Kp = 4.0f;
    pid_right.Ki = 2.0f;
    pid_right.Kd = 0.5f;

    pid_line.integral = 0;
    pid_line.last_error = 0;
    pid_line.last_error2 = 0;

    pid_angle.integral = 0;
    pid_angle.last_error = 0;
    pid_angle.last_error2 = 0;

    pid_pos.integral = 0;
    pid_pos.last_error = 0;
    pid_pos.last_error2 = 0;
}

void PID_Ctrl_Update(float fb_left, float fb_right)
{
    pid_left.feedback = fb_left;
    pid_right.feedback = fb_right;

    // PID_Compute_Position(&pid_left);
    // PID_Compute_Position(&pid_right);
    PID_Compute_Incremental(&pid_left);
    PID_Compute_Incremental(&pid_right);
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

void set_speed_pid_left(float kp, float ki, float kd)
{
    pid_left.Kp = kp;
    pid_left.Ki = ki;
    pid_left.Kd = kd;
}
void set_speed_pid_right(float kp, float ki, float kd)
{
    pid_right.Kp = kp;
    pid_right.Ki = ki;
    pid_right.Kd = kd;
}
