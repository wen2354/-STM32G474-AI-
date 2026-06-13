/*
 * motor.h
 *
 *  Created on: 2026年5月18日
 *      Author: wenkang
 */

#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"
void Motor_Init(void);
void Motor_SetSpeed(int16_t pwm);  /* pwm 范围 -999 ~ +999 */


#endif /* INC_MOTOR_H_ */
