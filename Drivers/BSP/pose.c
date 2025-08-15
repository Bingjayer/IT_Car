#include "pose.h"
#include "math.h"
static Odometry_t odo;
static const float pulses_per_rev = 11 * 4 * 20.41f; // 每转脉冲数
static const float wheel_circ = 0.205f;              // 轮周长
static const float wheelbase = 0.15f;                // 轮距

/**
 * @brief 更新里程计
 * @param dL_pulse 左轮脉冲数
 * @param dR_pulse 右轮脉冲数
 */
void Odometry_Update(int32_t dL_pulse, int32_t dR_pulse)
{
    float revL = dL_pulse / pulses_per_rev;
    float revR = dR_pulse / pulses_per_rev;
    float dsL = revL * wheel_circ;
    float dsR = revR * wheel_circ;
    odo.sL += dsL;
    odo.sR += dsR;
    float ds = (dsL + dsR) / 2.0f;
    odo.s += ds;
    float dtheta = (dsR - dsL) / wheelbase * 180.0f / (float)M_PI; // 角度增量，单位度
    odo.yaw_odo += dtheta;
    // 方向限制
    if (odo.yaw_odo > 180)
        odo.yaw_odo -= 360;
    else if (odo.yaw_odo < -180)
        odo.yaw_odo += 360;
}

void Odometry_Get(Odometry_t *out)
{
    *out = odo;
}
