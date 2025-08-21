#include "imu_jy61p.h"
#include "usart.h"
#include <string.h>
static IMUState_t imu;
static uint8_t frame[11];
static uint8_t idx = 0;
static float yaw_offset = 0.0f;   // 偏航角偏移量，用于校准
static float last_raw_yaw = 0.0f; // 上一次原始偏航角

// DMA 缓冲区定义
uint8_t imu_dma_buffer[IMU_DMA_BUFFER_SIZE];
static volatile uint16_t imu_last_pos = 0; // 上次已处理到的位置

static inline float normalize_angle(float a)
{
    while (a > 180.0f)
        a -= 360.0f;
    while (a < -180.0f)
        a += 360.0f;
    return a;
}

/*
 * @brief 解析IMU数据
 * @param None
 * @retval None
 */
static inline void parse(uint8_t *f)
{
    // f[0]=0x55 f[1]=type f[10]=sum
    uint8_t sum = 0;
    sum = f[0] + f[1] + f[2] + f[3] + f[4] + f[5] + f[6] + f[7] + f[8] + f[9];

    if (sum != f[10])
        return;
    uint8_t type = f[1];
    if (type == 0x53) // 角度帧
    {
        int16_t r = (int16_t)((int16_t)f[2] | ((int16_t)f[3] << 8));
        int16_t p = (int16_t)((int16_t)f[4] | ((int16_t)f[5] << 8));
        int16_t y = (int16_t)((int16_t)f[6] | ((int16_t)f[7] << 8));
        imu.roll = (r * 1.0) / 32768.0f * 180.f;
        imu.pitch = (p * 1.0) / 32768.0f * 180.f;
        float raw_yaw = (y * 1.0) / 32768.0f * 180.f;
        last_raw_yaw = raw_yaw;
        imu.yaw = normalize_angle(raw_yaw - yaw_offset);
    }
    // 0x50/0x51/0x52 可扩展
}

// 状态机逐字节接收（所有帧先完整收 11 字节）
void IMU_RxByte(uint8_t b)
{
    if (idx == 0)
    {
        if (b != 0x55)
            return;
        frame[idx++] = b;
        return;
    }
    frame[idx++] = b;
    if (idx == 2)
    {
        uint8_t t = frame[1];
        // 检查类型是否有效
        if (t != 0x50 && t != 0x51 && t != 0x52 && t != 0x53)
        {
            idx = 0;
            return;
        }
    }
    if (idx >= 11)
    {
        parse(frame);
        idx = 0; // 重置索引
    }
}

void IMU_Get(IMUState_t *out)
{
    *out = imu;
}

// 归零：把当前 yaw 作为零点
void IMU_ZeroYaw(void)
{
    yaw_offset = last_raw_yaw;
    imu.yaw = 0.0f;
}

// 启动 DMA + 使能 IDLE 中断
void IMU_UART_DMA_Start(void)
{
    // 使用 USART2

    HAL_UART_Receive_DMA(&huart2, imu_dma_buffer, IMU_DMA_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT); // 关闭半满中断
    imu_last_pos = 0;
}

void IMU_UART_IdleHandler(void)
{
    // 当前 DMA 写入位置 = 缓冲区长度 - 剩余计数
    uint16_t current_pos = IMU_DMA_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);
    uint16_t last = imu_last_pos;

    if (current_pos == last)
        return; // 没有新数据

    else if (current_pos > last)
    {

        for (uint16_t i = last; i < current_pos; i++)
        {
            IMU_RxByte(imu_dma_buffer[i]);
        }
    }
    else if (current_pos < last)
    {
        // 处理环形缓冲区的情况
        for (uint16_t i = last; i < IMU_DMA_BUFFER_SIZE; i++)
        {
            IMU_RxByte(imu_dma_buffer[i]);
        }
        for (uint16_t i = 0; i < current_pos; i++)
        {
            IMU_RxByte(imu_dma_buffer[i]);
        }
    }
    imu_last_pos = current_pos; // 更新上次处理位置
}
