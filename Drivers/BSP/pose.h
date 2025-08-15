#ifndef POSE_H
#define POSE_H
#include "main.h"

/**
 * @brief 里程计结构体
 * @note sL 和 sR 是左轮和右轮的行驶距离，s 是几何中心的行驶距离，yaw_odo 是航向角，范围在 -180° 到 180° 之间
 */
typedef struct
{
    float sL, sR;  // 左轮和右轮的行驶距离
    float s;       // 几何中心行驶距离
    float yaw_odo; // 航向角，-180°~180°
} Odometry_t;
void Odometry_Update(int32_t dL, int32_t dR);
void Odometry_Get(Odometry_t *out);
#endif // POSE_H