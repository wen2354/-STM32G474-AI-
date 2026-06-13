/*
 * encoder.h
 *
 *  Created on: 2026年5月18日
 *      Author: wenkang
 */

#ifndef __ENCODER_H
#define __ENCODER_H
#include "main.h"
void   Encoder_SyncCount(void);
void   Encoder_PrepareResume(void);
void   Encoder_Init(void);
void   Encoder_Update(void);    /* 在 50ms 定时中断里调用 */
float  Encoder_GetRPM(void);    /* 获取最新转速，单位 RPM */
int32_t Encoder_GetCount(void); /* 获取累计计数（带正负） */


#endif /* INC_ENCODER_H_ */
