#ifndef IMU_JY61P_H
#define IMU_JY61P_H
#include "main.h"
typedef struct
{
    float yaw, pitch, roll;
} IMUState_t;

void IMU_RxByte(uint8_t b);
void IMU_Get(IMUState_t *out);
#endif // IMU_JY61P_H
