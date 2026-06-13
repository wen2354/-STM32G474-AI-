/*
 * encoder.c
 *
 *  Created on: 2026年5月18日
 *      Author: wenkang
 */


#include "encoder.h"
#include "tim.h"

/* 输出轴一圈脉冲数 = 11 PPR × 56 减速比 × 4 倍频 = 2464 */
#define PULSE_PER_ROUND   2464.0f
/* 采样周期 50ms */
#define SAMPLE_PERIOD_S   0.05f

static int32_t last_count   = 0;
static int32_t total_count  = 0;
static float   current_rpm  = 0.0f;
static volatile uint8_t skip_first = 0;

void Encoder_Init(void)
{
    /* 启动编码器模式，两个通道都要启动 */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    last_count  = 0;
    total_count = 0;
    current_rpm = 0.0f;
    skip_first  = 0;

    /* 启动 50ms 定时中断 */
    HAL_TIM_Base_Start_IT(&htim6);
}

/* 数据采集恢复 TIM6 前调用：同步编码器计数 + 让下一次中断跳过 RPM 更新 */
void Encoder_PrepareResume(void)
{
    last_count = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    skip_first = 1;
}

/* 在 TIM6 50ms 中断里调用 */
void Encoder_Update(void)
{
    int32_t now   = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
    int32_t delta = now - last_count;
    last_count    = now;

    if (skip_first) {
        skip_first = 0;
        return;   /* 保留停止前的 current_rpm，让 PID 维持原状态 */
    }

    total_count += delta;
    current_rpm = ((float)delta / SAMPLE_PERIOD_S / PULSE_PER_ROUND) * 60.0f;
}

float Encoder_GetRPM(void)
{
    return current_rpm;
}

int32_t Encoder_GetCount(void)
{
    return total_count;
}
