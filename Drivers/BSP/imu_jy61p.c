#include "imu_jy61p.h"
#include "usart.h"
static IMUState_t imu;
static uint8_t f[11];
static uint8_t idx;
static float yaw_offset = 0.0f;   // 偏航角偏移量，用于校准
static float last_raw_yaw = 0.0f; // 上一次原始偏航角

/*
 * @brief 解析IMU数据
 * @param None
 * @retval None
 */
static void parse(void)
{
    if (f[0] != 0x55)
        return;
    uint8_t sum = 0;
    for (int i = 0; i < 10; i++)
        sum += f[i];
    if (sum != f[10])
        return;
    if (f[1] == 0x53)
    {
        int16_t r = f[2] | (f[3] << 8);
        int16_t p = f[4] | (f[5] << 8);
        int16_t y = f[6] | (f[7] << 8);
        imu.roll = r / 32768.0f * 180.f;
        imu.pitch = p / 32768.0f * 180.f;
        float raw_yaw = y / 32768.0f * 180.f;
        last_raw_yaw = raw_yaw;
        imu.yaw = normalize_angle(raw_yaw - yaw_offset);
    }
}

void IMU_RxByte(uint8_t b)
{
    if (idx == 0 && b != 0x55)
        return;
    f[idx++] = b;
    if (idx >= 11)
    {
        parse();
        idx = 0;
    }
}

void IMU_Get(IMUState_t *out)
{
    *out = imu;
}

static inline float normalize_angle(float a)
{
    while (a > 180.0f)
        a -= 360.0f;
    while (a < -180.0f)
        a += 360.0f;
    return a;
}

// 归零：把当前 yaw 作为零点
void IMU_ZeroYaw(void)
{
    yaw_offset = last_raw_yaw;
    imu.yaw = 0.0f;
}
