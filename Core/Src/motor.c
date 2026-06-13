/*
 * motor.c
 *
 *  Created on: 2026年5月18日
 *      Author: wenkang
 */


#include "motor.h"
#include "tim.h"

void Motor_Init(void)
{
    /* 启动 TIM1_CH1 的 PWM 输出 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);

    /* 拉高 STBY，使能 TB6612 */
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

    /* 初始停机 */
    Motor_SetSpeed(0);
}

void Motor_SetSpeed(int16_t pwm)
{
    /* 限幅，防止超出 ARR */
    if (pwm >  999) pwm =  999;
    if (pwm < -999) pwm = -999;

    if (pwm > 0)
    {
        /* 正转：AIN1=1, AIN2=0 */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pwm);
    }
    else if (pwm < 0)
    {
        /* 反转：AIN1=0, AIN2=1 */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, -pwm);
    }
    else
    {
        /* 停止（滑行） */
        HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    }
}
