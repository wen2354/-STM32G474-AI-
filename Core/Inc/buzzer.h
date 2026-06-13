#ifndef __BUZZER_H
#define __BUZZER_H

#include "main.h"

#define BUZZER_GPIO_PORT     GPIOC
#define BUZZER_GPIO_PIN      GPIO_PIN_0

void Buzzer_Init(void);
void Buzzer_On(void);
void Buzzer_Off(void);
void Buzzer_Beep(uint16_t ms);
void Buzzer_AlarmPattern(void);
void Buzzer_StartTone(void);
void Buzzer_StopTone(void);
void Buzzer_AbnormalTone(void);
void Buzzer_StartupTone(void);

#endif
