#include "PID.h"
#include "encoder.h"
#include "line_sensor.h"
#include "imu_jy61p.h"
#include "motor.h"
#include "control.h"
#include <math.h>

//

#define BASE_PWM_MAX 900.0f           /* 位置/巡航基础 PWM 上限（留余量给差分） */
#define BASE_PWM_MIN_START 120.0f     /* 起步最小基础 PWM（克服静摩擦） */
#define DIFF_PWM_LIMIT_DEFAULT 200.0f /* 线路/角度差分 PWM 限幅 */
#define ALPHA_DEFAULT 0.6f            /* 线路:角度 融合权重 */
#define ACC_PWM_STEP_DEFAULT 40.0f    /* 每 10ms 基础 PWM 最大增加量 */
#define DEC_PWM_STEP_DEFAULT 60.0f    /* 每 10ms 基础 PWM 最大减少量（制动） */
#define CRUISE_PWM_DEFAULT 100.0f     /* 循迹模式巡航基础 PWM */
#define POS_TOLERANCE_PULSES 50       /* 位置完成：剩余脉冲阈值 */
#define SPEED_PULSE_FULL_EST 60.0f    /* 90% PWM (~BASE_PWM_MAX) 时 每10ms 平均脉冲数(需实测) */
#define BRAKE_DISTANCE_PULSES 800     /* 进入减速区域的“估计制动距离”脉冲（粗略） */

#define LINE_TUNE_GAIN 10.0f         // 循迹误差放大系数
#define LINE_ERR_SLOW_START 0.5f     // 直线微调起始误差（降低阈值）
#define LINE_ERR_SLOW_FULL 1.0f      // 直线微调最大误差（降低阈值）
#define LINE_ERR_TURN_THRESHOLD 1.5f // 转弯阈值：误差大于此值时保持全速
#define CRUISE_MIN_PWM 60.0f         // 降速下限

static uint8_t g_mode = CTRL_MODE_TUNE; // 运行模式

// static float g_alpha = ALPHA_DEFAULT;                   // 线路:角度 融合权重
static float g_diff_limit = DIFF_PWM_LIMIT_DEFAULT;     // 线路/角度差分 PWM 限幅
static float g_acc_pwm_step = ACC_PWM_STEP_DEFAULT;     // 每 10ms 基础 PWM 最大增加量
static float g_dec_pwm_step = DEC_PWM_STEP_DEFAULT;     // 每 10ms 基础 PWM 最大减少量（制动）
static float g_cruise_pwm = CRUISE_PWM_DEFAULT;         // 循迹模式巡航基础 PWM
static int32_t g_pos_target_pulses = 0;                 // 位置目标脉冲数
static int32_t g_pos_tol_pulses = POS_TOLERANCE_PULSES; // 位置完成：剩余脉冲阈值

static float g_left_target_pulses = 0.0f;
static float g_right_target_pulses = 0.0f;

uint8_t g_pos_done = 0; // 位置完成标志

/* 速度反馈 -> “等效 PWM” 映射因子：
   speed_feedback_pwm = pulses_10ms * (BASE_PWM_MAX / SPEED_PULSE_FULL_EST) */
static float g_speed_k = (BASE_PWM_MAX / SPEED_PULSE_FULL_EST);

// static float g_yaw_target = 0.0f; // 目标航向（角度）

// static uint8_t g_yaw_adapt_enable = 0; // 自适应航向使能

// static float g_line2yaw_k = 0.05f; // 每 10ms： yaw += -line_error * k (度)

static float g_base_pwm_last = 0.0f; // 上一周期基础 PWM

float g_pos_err = 0.0f;       // 位置误差
float g_base_pwm_ref = 0.0f;  // 参考基础 PWM
float g_w_mix_pwm = 0.0f;     // 速度与航向混合 PWM
float g_line_out_pwm = 0.0f;  // 线路跟踪输出 PWM
float g_angle_out_pwm = 0.0f; // 角度控制输出 PWM

int16_t g_left_target_pwm = 0;  // 左轮目标 PWM
int16_t g_right_target_pwm = 0; // 右轮目标 PWM

static int16_t g_last_out_left = 0;  // 左轮上一周期输出 PWM
static int16_t g_last_out_right = 0; // 右轮上一周期输出 PWM

static uint8_t line_lost_cnt = 0; // 线路丢失计数

/*
 * 限幅函数
 */
static inline float clampf(float v, float mn, float mx)
{
    if (v < mn)
        return mn;
    if (v > mx)
        return mx;
    return v;
}

/* 基础 PWM 加/减速限制 */
static float ramp_base_pwm(float target_pwm)
{
    float diff = target_pwm - g_base_pwm_last;

    if (diff > g_acc_pwm_step)
        diff = g_acc_pwm_step;

    if (diff < -g_dec_pwm_step)
        diff = -g_dec_pwm_step;

    g_base_pwm_last += diff;

    if (g_base_pwm_last > BASE_PWM_MAX)
        g_base_pwm_last = BASE_PWM_MAX;
    if (g_base_pwm_last < -BASE_PWM_MAX)
        g_base_pwm_last = -BASE_PWM_MAX;
    return g_base_pwm_last;
}

void Control_Init(void)
{
    g_mode = CTRL_MODE_TUNE;
    g_pos_done = 0;
    g_base_pwm_last = 0;
}

void Control_SetMode(uint8_t mode)
{
    if (mode > 2)
        mode = 0;

    Motor_SetSignedPWM(0, 0);
    g_mode = mode;
    g_pos_done = 0;
    g_base_pwm_last = 0;
    g_base_pwm_ref = 0;
    g_w_mix_pwm = 0;
    g_angle_out_pwm = 0;
    g_line_out_pwm = 0;
    // g_yaw_target = 0;

    // g_left_target_pwm = 0;
    // g_right_target_pwm = 0;
    g_left_target_pulses = 0;
    g_right_target_pulses = 0;
    g_last_out_left = g_last_out_right = 0;
    g_pos_err = 0.0f;

    PID_Reset();
    Encoder_Reset();

    if (g_mode == CTRL_MODE_TRACK || g_mode == CTRL_MODE_POS)
    {
        // Control_LockYawToCurrent();
        g_pos_target_pulses = 0; // 清除位置目标
        // PID_SetPwmParams(g_speed_k); // 转换PID参数
    }
}

uint8_t Control_GetMode(void)
{
    return g_mode;
}

void Control_SetCruisePWM(uint16_t pwm)
{
    g_cruise_pwm = clampf(pwm, 0, BASE_PWM_MAX);
}

void Control_SetPositionTargetPulses(int32_t pulses)
{
    g_pos_target_pulses = pulses;
    g_pos_done = 0;
    g_base_pwm_last = 0;
    g_base_pwm_ref = 0;
    PID_Reset(); /* 重置位置/速度环积分 */
}

void Control_SetPositionTargetMeters(float meters)
{
    // 转换：米 -> 脉冲

    const float pulses_per_rev = 11.0f * 4.0f * 20.41f;
    const float wheel_circ = 0.205f;
    float rev = (meters / wheel_circ);
    int32_t pulses = (int32_t)(rev * pulses_per_rev + (rev >= 0 ? 0.5f : -0.5f));
    Control_SetPositionTargetPulses(pulses);
}

float Control_GetPositionTargetMeters(void)
{
    const float pulses_per_rev = 11.0f * 4.0f * 20.41f;
    const float wheel_circ = 0.205f;
    float rev = (float)g_pos_target_pulses / pulses_per_rev;
    return rev * wheel_circ;
}

int32_t Control_GetPositionTargetPulses(void)
{
    return g_pos_target_pulses;
}
uint8_t Control_IsPositionDone(void)
{
    return g_pos_done;
}
void Control_SetAlpha(float alpha_mix)
{
    // g_alpha = clampf(alpha_mix, 0.0f, 1.0f);
}
void Control_LockYawToCurrent(void)
{
    IMUState_t imu;
    IMU_Get(&imu);
    // g_yaw_target = imu.yaw;
}
void Control_SetYawTarget(float yaw_deg)
{
    // g_yaw_target = yaw_deg;
}

void Control_EnableYawAdapt(uint8_t en)
{
    // g_yaw_adapt_enable = en ? 1 : 0;
}
void Control_SetLine2YawGain(float k_deg_per_step)
{
    if (k_deg_per_step < 0)
        k_deg_per_step = 0;
    // g_line2yaw_k = k_deg_per_step;
}

void Control_SetPosTolerancePulses(int32_t tol)
{
    if (tol < 1)
        tol = 1;
    g_pos_tol_pulses = tol;
}

void Control_SetAccelLimitPWM(uint16_t acc_pwm_step)
{
    g_acc_pwm_step = acc_pwm_step;
}

void Control_SetDiffLimit(uint16_t diff_limit_pwm)
{
    g_diff_limit = diff_limit_pwm;
}
void Control_SetBrakeDecelPWM(uint16_t dv_max_per_10ms)
{
    g_dec_pwm_step = dv_max_per_10ms;
}

int16_t Control_GetLastOutputLeft(void)
{
    return g_last_out_left;
}
int16_t Control_GetLastOutputRight(void)
{
    return g_last_out_right;
}

/**
 * @brief 10ms控制任务, 主要用于外环（位置）、中环（速度、角度）控制
 */
void Control_Cascade_Outer_10ms(void)
{
    if (g_mode == CTRL_MODE_TUNE)
    {
        return; // 仅速度环调参
    }

    // 外环：位置控制
    //  动态基础PWM
    if (g_mode == CTRL_MODE_POS && !g_pos_done)
    {
        // 当前平均位置用编码器计数平均值
        int32_t cntL = Encoder_GetLeftCount();
        int32_t cntR = Encoder_GetRightCount();
        int32_t pos_avg = (-cntL + cntR) / 2;

        g_pos_err = (float)(g_pos_target_pulses - pos_avg);

        // 位置PID，输出期望占空比
        float pos_out = PID_Pos_Update((float)g_pos_target_pulses, (float)pos_avg);

        // 自主减速逻辑：距离越近削减上限
        float dist_abs = fabsf(g_pos_err); // 位置误差绝对值
        float dyn_cap = BASE_PWM_MAX;
        if (dist_abs < BRAKE_DISTANCE_PULSES)
        {
            float ratio = dist_abs / (float)BRAKE_DISTANCE_PULSES; // 距离占比例
            if (ratio < 0.1f)
            {
                ratio = 0.1f;
            }
            dyn_cap = BASE_PWM_MAX * ratio;
        }

        // 限制输出
        float base_target = pos_out;
        if (base_target > dyn_cap) // 限制最大输出
        {
            base_target = dyn_cap;
        }
        if (base_target < -dyn_cap) // 限制最小输出
        {
            base_target = -dyn_cap;
        }
        // 起步死区：若还没到容差且base_target小于起步门限,推到门限
        if (dist_abs > g_pos_tol_pulses && fabsf(base_target) < BASE_PWM_MIN_START)
        {
            base_target = (base_target >= 0 ? 1.f : -1.f) * BASE_PWM_MIN_START;
        }
        g_base_pwm_ref = ramp_base_pwm(base_target); // 加/减速限制

        // 到点判定
        if (dist_abs <= g_pos_tol_pulses && fabsf(g_base_pwm_ref) < BASE_PWM_MIN_START)
        {
            // 到达目标位置，停止运动
            g_pos_done = 1;
            g_base_pwm_ref = 0;
            g_base_pwm_last = 0;
            PID_Reset(); // 清积分
            // PID_SetPwmParams(g_speed_k); // 转换PID参数
            // Control_LockYawToCurrent();
        }
    }
    // 循迹模式,固定基础PWM
    else if (g_mode == CTRL_MODE_TRACK)
    {
        g_pos_err = 0;
        g_base_pwm_ref = g_cruise_pwm;
    }
    else
    {
        if (g_pos_done && g_mode == CTRL_MODE_POS)
        {
            g_base_pwm_ref = 0;
        }
    }

    // 中环：循迹+角度控制（无角度环）
    LineSensor_t ls;
    LineSensor_Get(&ls);
    // IMUState_t imu;
    // IMU_Get(&imu);

    if (ls.valid)
    {
        line_lost_cnt = 0;
    }
    else if (g_mode != CTRL_MODE_TUNE)
    {
        if (line_lost_cnt < 255)
            line_lost_cnt++;
        /*         if (line_lost_cnt == 10)
                { // 约 10*10ms = 100ms
                    Control_LockYawToCurrent();
                    Control_EnableYawAdapt(0); // 暂停自适应
                } */
    }
    /*     // 在重新有效时重新开启
        if (ls.valid && line_lost_cnt == 0 && !g_yaw_adapt_enable)
            Control_EnableYawAdapt(1);

        // 航向目标自适应（慢漂移）：仅在有线路有效且启用时
        if ((g_mode == CTRL_MODE_TRACK || g_mode == CTRL_MODE_POS) && g_yaw_adapt_enable && ls.valid)
        {
            // yaw_target += (-line_error) * k
            g_yaw_target += (-ls.line_error) * g_line2yaw_k;
            // 包络到 -180~180
            if (g_yaw_target > 180)
                g_yaw_target -= 360;
            else if (g_yaw_target < -180)
                g_yaw_target += 360;
        } */
    if (g_mode == CTRL_MODE_TRACK || g_mode == CTRL_MODE_POS && !g_pos_done)
    {
        if (ls.valid)
        {
            // 循迹PID, 计算期望差分PWM
            g_line_out_pwm = PID_Line_Update(0.0f, (ls.line_error * (float)LINE_TUNE_GAIN));
            line_lost_cnt = 0;

            /*             // 巡航动态降速
                        float k = 1.0f;
                        if (fabsf(ls.line_error) >= LINE_ERR_SLOW_FULL)
                            k = 0.0f;
                        else if (fabsf(ls.line_error) >= LINE_ERR_SLOW_START)
                            k = (LINE_ERR_SLOW_FULL - fabsf(ls.line_error)) / (LINE_ERR_SLOW_FULL - LINE_ERR_SLOW_START);
                        float dyn = g_base_pwm_ref * (0.6f + k * 0.4f); // 降速到60%~100%
                        if (dyn < CRUISE_MIN_PWM)
                        {
                            dyn = CRUISE_MIN_PWM;
                        }
                        g_base_pwm_ref = dyn; */
            float err_abs = fabsf(ls.line_error);
            if (err_abs >= LINE_ERR_TURN_THRESHOLD)
            {
                g_base_pwm_ref = g_cruise_pwm; // 大于转弯阈值时全速
            }
            else
            {
                float k = 1.0f;
                if (err_abs >= LINE_ERR_SLOW_FULL)
                {
                    k = 0.6f;
                }
                else if (err_abs >= LINE_ERR_SLOW_START)
                {
                    k = 0.6f + (1.0f - 0.6f) * (LINE_ERR_SLOW_FULL - err_abs) / (LINE_ERR_SLOW_FULL - LINE_ERR_SLOW_START);
                }
                float dyn = g_base_pwm_ref * k; // 降速到60%~100%
                if (dyn < CRUISE_MIN_PWM)
                {
                    dyn = CRUISE_MIN_PWM;
                }
                g_base_pwm_ref = dyn;
            }
        }
        else
        {
            g_line_out_pwm = 0.0f;                // 无效数据时不输出
            g_base_pwm_ref = ramp_base_pwm(0.0f); // 渐进减速到0
        }
        /*  // 角度PID，计算期望航向PWM
            g_angle_out_pwm = PID_Angle_Update(g_yaw_target, imu.yaw);
         // 混合线路与角度输出
         g_w_mix_pwm = g_alpha * g_line_out_pwm + (1.0f - g_alpha) * g_angle_out_pwm; */
        g_w_mix_pwm = g_line_out_pwm;
        if (g_w_mix_pwm > g_diff_limit)
        {
            g_w_mix_pwm = g_diff_limit; // 限幅
        }
        if (g_w_mix_pwm < -g_diff_limit)
        {
            g_w_mix_pwm = -g_diff_limit; // 限幅
        }
        if (!ls.valid && line_lost_cnt > 10)
        {
            g_w_mix_pwm = 0.0f; // 失去线路时停止输出
        }
    }
    else
    {
        // 无循迹/角度控制时，输出为0
        g_line_out_pwm = 0.0f;
        g_angle_out_pwm = 0.0f;
        g_w_mix_pwm = 0.0f;
    }

    // 内环：速度控制

    // 根据方向调整目标值
    float left_target_pwm = (-g_base_pwm_ref + g_w_mix_pwm); // 左轮反转
    float right_target_pwm = (g_base_pwm_ref + g_w_mix_pwm); // 右轮正转
    // 限制目标值
    if (left_target_pwm > PWM_MAX)
    {
        left_target_pwm = PWM_MAX;
    }
    if (left_target_pwm < -PWM_MAX)
    {
        left_target_pwm = -PWM_MAX;
    }
    if (right_target_pwm > PWM_MAX)
    {
        right_target_pwm = PWM_MAX;
    }
    if (right_target_pwm < -PWM_MAX)
    {
        right_target_pwm = -PWM_MAX;
    }

    // 更新目标PWM
    // g_left_target_pwm = (int16_t)(left_target);
    // g_right_target_pwm = (int16_t)(right_target);

    // 转换为目标脉冲增量（10ms）
    g_left_target_pulses = left_target_pwm / g_speed_k;
    g_right_target_pulses = right_target_pwm / g_speed_k;
}

void Control_Speed_Inner_10ms(void)
{
    if (g_mode == CTRL_MODE_TUNE)
    {
        return; // 调参模式不使用串级生成目标
    }

    // 速度反馈转换为等效PWM
    int32_t dbL = Encoder_GetLeftDelta();
    int32_t dbR = Encoder_GetRightDelta();

    // float fbL_pwm = (float)dL * g_speed_k;
    // float fbR_pwm = (float)dR * g_speed_k;

    set_pid_target_left((int32_t)g_left_target_pulses);
    set_pid_target_right((int32_t)g_right_target_pulses);

    // 速度PID, 计算期望速度PWM
    PID_Ctrl_Update(dbL, dbR);

    int16_t outL = pid_get_left_signed_pwm();
    int16_t outR = pid_get_right_signed_pwm();

    // 限制输出
    if (outL > (int16_t)PWM_MAX)
        outL = (int16_t)PWM_MAX;
    if (outL < -(int16_t)PWM_MAX)
        outL = -(int16_t)PWM_MAX;
    if (outR > (int16_t)PWM_MAX)
        outR = (int16_t)PWM_MAX;
    if (outR < -(int16_t)PWM_MAX)
        outR = -(int16_t)PWM_MAX;

    g_last_out_left = outL;
    g_last_out_right = outR;

    Motor_SetSignedPWM(outL, outR);
}

/**
 * @function: 获取当前已行驶距离（米）
 * @return: 行驶距离（米）
 */
float Control_GetDistanceMeters(void)
{
    const float pulses_per_rev = 11.0f * 4.0f * 20.41f; // 车轮转一圈，编码器捕获的脉冲数（线数11，四倍频,霍尔编码器减速比：20.41）
    const float wheel_circ = 0.205f;                    // 车轮周长（m）
    int32_t cntL = Encoder_GetLeftCount();
    int32_t cntR = Encoder_GetRightCount();
    int32_t pos_avg = (-cntL + cntR) / 2;
    float rev = pos_avg / pulses_per_rev;
    return rev * wheel_circ;
}
