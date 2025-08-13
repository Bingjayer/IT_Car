#include "imu_jy61p.h"
#include "usart.h"
static IMUState_t imu;
static uint8_t f[11];
static uint8_t idx;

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
        imu.yaw = y / 32768.0f * 180.f;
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
