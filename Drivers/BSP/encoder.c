#include "encoder.h"
#include "tim.h"

static int32_t lastL, lastR;
static float speedL, speedR;
static int32_t totalL, totalR;
static int32_t DL, DR;

static KF_t kfL = {0, 50.0f, 3.0f, 30.0f}; // 初始 P 大一些，Q/R 可调
static KF_t kfR = {0, 50.0f, 3.0f, 30.0f};

static inline float KF_Update(KF_t *k, float z)
{
    // 预测
    k->P += k->Q;
    // 增益
    float K = k->P / (k->P + k->R);
    // 更新
    k->v += K * (z - k->v);
    k->P = (1.0f - K) * k->P;
    return k->v;
}

void Encoder_Init(void)
{
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    lastL = (int32_t)__HAL_TIM_GET_COUNTER(&htim3);
    lastR = (int32_t)__HAL_TIM_GET_COUNTER(&htim4);

    totalL = 0;
    totalR = 0;

    kfL.v = 0;
    kfL.P = 50.0f;
    kfR.v = 0;
    kfR.P = 50.0f;
}

void Encoder_Reset(void)
{

    TIM3->CNT = 0;
    TIM4->CNT = 0;

    lastL = 0;
    lastR = 0;

    totalL = 0;
    totalR = 0;

    kfL.v = 0;
    kfL.P = 50.0f;
    kfR.v = 0;
    kfR.P = 50.0f;
}

void Encoder_Update_10ms(void) // 10ms
{
    int32_t nowL = (int32_t)__HAL_TIM_GET_COUNTER(&htim3);
    int32_t nowR = (int32_t)__HAL_TIM_GET_COUNTER(&htim4);

    int32_t dL = nowL - lastL; // 左轮增量
    int32_t dR = nowR - lastR; // 右轮增量

    lastL = nowL;
    lastR = nowR;

    // 16位溢出
    if (dL > 32767)
        dL -= 65536;
    if (dL < -32768)
        dL += 65536;

    if (dR > 32767)
        dR -= 65536;
    if (dR < -32768)
        dR += 65536;

    // 滤波后的脉冲增量
    float dL_f = KF_Update(&kfL, (float)dL);
    float dR_f = KF_Update(&kfR, (float)dR);

    DL = dL_f;
    DR = dR_f;

    totalL += dL_f;
    totalR += dR_f;

    // 转速换算（编码器总脉冲/轮一周）
    // 需要根据你的减速比 G 与编码器线数 N： pulses_per_rev = N * 4 * G
    const float pulses_per_rev = 11 * 4 * 20.41; // 编码器线数 * 四倍频 * 减速比

    // rev/s （转/秒）
    speedL = (float)dL_f * 100.0f / pulses_per_rev;
    speedR = (float)dR_f * 100.0f / pulses_per_rev;
}

float Encoder_GetLeftSpeed(void)
{
    return speedL;
}
float Encoder_GetRightSpeed(void)
{
    return speedR;
}
int32_t Encoder_GetLeftCount(void)
{
    return totalL;
}
int32_t Encoder_GetRightCount(void)
{
    return totalR;
}

int32_t Encoder_GetLeftDelta(void)
{
    return DL;
}

int32_t Encoder_GetRightDelta(void)
{
    return DR;
}
