#ifndef IMU_JY61P_H
#define IMU_JY61P_H
#include "main.h"
/*
@brief IMU数据结构体, 包含yaw(航向角), pitch(俯仰角), roll(滚转角)
*/
typedef struct
{
    float yaw, pitch, roll;
} IMUState_t;

void IMU_RxByte(uint8_t b);
void IMU_Get(IMUState_t *out);
void IMU_ZeroYaw(void);

#endif // IMU_JY61P_H
