#ifndef __PID_H
#define __PID_H

#include "main.h"

typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float target;
    float measure;

    float error;
    float error_last;
    float integral;

    float out_max;
    float out_min;
    float integral_max;

    float output;
} PID_t;

void PID_Reset(void);
void  PID_SpeedInit(float kp, float ki, float kd);
void  PID_SpeedLoop(void);
void  PID_SetTarget(float rpm);
float PID_GetTarget(void);
float PID_GetOutput(void);


#endif
