#include "line_sensor.h"
#include <string.h>
#include "adc.h"

static LineSensor_t ls;
static uint16_t adc_buf[8];
static uint16_t thresholds[8] = {2000, 2000, 2000, 2000, 2000, 2000, 2000, 2000}; // 模拟量数据阈值（0~4095）

void LineSensor_Init(void)
{
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 8);
}

void LineSensor_Update(void)
{
    memcpy(ls.raw, adc_buf, sizeof(adc_buf));
    int sum = 0, wsum = 0;
    const int w[8] = {-3, -2, -1, 0, 0, 1, 2, 3}; // 滤波权重
    for (int i = 0; i < 8; i++)
    {
        uint8_t v = (adc_buf[i] < thresholds[i]) ? 1 : 0; // 黑线电压低
        ls.bin[i] = v;
        if (v)
        {
            sum++;
            wsum += w[i]; // 计算加权和
        }
    }
    if (sum == 0)
    {
        ls.valid = 0;
        ls.line_error = 0.0f; // 无线时误差为0
    }
    else
    {
        ls.valid = 1;
        ls.line_error = (float)wsum / sum;
    }
}

void LineSensor_Get(LineSensor_t *out)
{
    *out = ls; // 获取当前线传感器数据
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        LineSensor_Update();
    }
}
