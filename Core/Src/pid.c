#include "pid.h"
#include "motor.h"
#include "encoder.h"

static PID_t speed_pid;
static float target_rpm = 0.0f;

/* 内部函数：PID 初始化 */
static void PID_Init(PID_t *pid, float kp, float ki, float kd)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;

    pid->target = 0;
    pid->measure = 0;
    pid->error = 0;
    pid->error_last = 0;
    pid->integral = 0;
    pid->output = 0;

    pid->out_max = 999.0f;
    pid->out_min = -999.0f;
    pid->integral_max = 2000.0f;
}

/* 内部函数：PID 计算 */
static float PID_Calc(PID_t *pid, float target, float measure)
{
    pid->target = target;
    pid->measure = measure;
    pid->error = target - measure;

    /* 积分项 + 限幅 */
    pid->integral += pid->error;
    if (pid->integral >  pid->integral_max) pid->integral =  pid->integral_max;
    if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;

    /* 微分项 */
    float derivative = pid->error - pid->error_last;
    pid->error_last = pid->error;

    /* PID 公式 */
    pid->output = pid->Kp * pid->error
                + pid->Ki * pid->integral
                + pid->Kd * derivative;

    /* 输出限幅 */
    if (pid->output > pid->out_max) pid->output = pid->out_max;
    if (pid->output < pid->out_min) pid->output = pid->out_min;

    return pid->output;
}

/* 对外接口：初始化速度环 */
void PID_SpeedInit(float kp, float ki, float kd)
{
    PID_Init(&speed_pid, kp, ki, kd);
    target_rpm = 0.0f;
}

/* 对外接口：在 TIM6 50ms 中断里调用 */
void PID_SpeedLoop(void)
{
    /* 目标为 0 时直接停机，避免积分残留导致抖动 */
    if (target_rpm == 0.0f)
    {
        speed_pid.integral = 0;
        speed_pid.error_last = 0;
        speed_pid.output = 0;
        Motor_SetSpeed(0);
        return;
    }

    float rpm_now = Encoder_GetRPM();
    float pwm_out = PID_Calc(&speed_pid, target_rpm, rpm_now);
    Motor_SetSpeed((int16_t)pwm_out);
}

/* 对外接口：设置目标 RPM */
void PID_SetTarget(float rpm)
{
    target_rpm = rpm;
}

float PID_GetTarget(void)
{
    return target_rpm;
}

float PID_GetOutput(void)
{
    return speed_pid.output;
}

void PID_Reset(void)
{
    speed_pid.error = 0;
    speed_pid.error_last = 0;
    speed_pid.integral = 0;
    speed_pid.output = 0;
}

