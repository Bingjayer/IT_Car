#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H
#include "main.h"

typedef struct
{
    uint16_t raw[8];  // 原始ADC值
    uint8_t bin[8];   // 二值化结果
    float line_error; // 线偏差
    uint8_t valid;    // 数据有效性
} LineSensor_t;

void LineSensor_Init(void);
void LineSensor_Update(void);
void LineSensor_Get(LineSensor_t *out);

#endif // LINE_SENSOR_H
