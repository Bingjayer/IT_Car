#include "PID.h"
#include "encoder.h"
#include "line_sensor.h"
#include "imu_jy61p.h"
#include "motor.h"
#include "pose.h"
#include "control.h"
#include <math.h>

static float g_alpha = 0.6f;
static float g_wheelbase = 0.15f;
static float g_v_limit = 0.5f;
static float g_w_limit = 120.0f; // deg/s
static float g_last_v_base = 0;
static float g_acc_limit = 0.4f; // m/s^2
static float g_yaw_target = 0;
static float g_pos_target = 0.0f;
static uint8_t g_mode = 1; // TRACK

// 供协议发送的外部变量
float g_w_line_out = 0, g_w_yaw_out = 0, g_line_err = 0, g_yaw_meas = 0;

static float limit(float v, float m)
{
    if (v > m)
        return m;
    if (v < -m)
        return -m;
    return v;
}

void Control_Outer_10ms(void)
{
    LineSensor_t ls;
    LineSensor_Get(&ls);
    IMUState_t imu;
    IMU_Get(&imu);
    g_line_err = ls.line_error;
    g_yaw_meas = imu.yaw;

    // 位置环（可选）
    if (g_mode == 2)
    { // POSITION 模式
        // 获取里程
        Odometry_t o;
        Odometry_Get(&o);
        float v_base_ref = PID_Pos_Update(g_pos_target, o.s);
        // 限幅/加速度
        float dv = v_base_ref - g_last_v_base;
        float dv_max = g_acc_limit * 0.01f; // 10ms 周期
        if (dv > dv_max)
            dv = dv_max;
        else if (dv < -dv_max)
            dv = -dv_max;
        g_last_v_base += dv;
    }

    // 循迹环 (line_error -> 角速度)
    if (g_mode == 1 || g_mode == 2)
    {
        if (ls.valid)
        {
            g_w_line_out = PID_Line_Update(0, ls.line_error); // 输出可视为 deg/s
        }
        else
        {
            g_w_line_out = 0;
        }
        // 角度环
        g_w_yaw_out = PID_Angle_Update(g_yaw_target, imu.yaw);
    }
    else
    {
        g_w_line_out = 0;
        g_w_yaw_out = 0;
    }
}

void Control_Speed_5ms(void)
{
    // 合成角速度
    float w_ref = g_alpha * g_w_line_out + (1 - g_alpha) * g_w_yaw_out;
    w_ref = limit(w_ref, g_w_limit);

    // 基础速度（若无位置环，用固定值）
    float v_base = (g_mode == 0) ? 0 : ((g_mode == 2) ? g_last_v_base : 0.25f);

    // 差速分配 (deg/s -> rad/s)
    float w_rad = w_ref * (float)M_PI / 180.0f;
    float vL_ref = v_base - (g_wheelbase / 2.0f) * w_rad;
    float vR_ref = v_base + (g_wheelbase / 2.0f) * w_rad;

    // 获取反馈 (当前还是 rev/s，需要统一换算；这里假设 speed 已换成 m/s，若没有需 * wheel_circ)
    float fbL = Encoder_GetLeftSpeed(); // TODO: 转 m/s
    float fbR = Encoder_GetRightSpeed();

    // 调用速度环（已有 PID_Ctrl_Update 但我们要分别设置 target= vL_ref/vR_ref）
    set_pid_target_left((int32_t)(vL_ref * 1000)); // 示例：放大1000
    set_pid_target_right((int32_t)(vR_ref * 1000));
    PID_Ctrl_Update(fbL * 1000, fbR * 1000);

    // 输出
    Motor_SetSignedPWM(pid_get_left_pwm() * ((vL_ref >= 0) ? 1 : -1),
                       pid_get_right_pwm() * ((vR_ref >= 0) ? 1 : -1));
}