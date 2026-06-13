#include "buzzer.h"

void Buzzer_Init(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}

void Buzzer_On(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_SET);
}

void Buzzer_Off(void)
{
    HAL_GPIO_WritePin(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN, GPIO_PIN_RESET);
}

void Buzzer_Beep(uint16_t ms)
{
    Buzzer_On();
    HAL_Delay(ms);
    Buzzer_Off();
}

void Buzzer_AlarmPattern(void)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        Buzzer_Beep(100);
        HAL_Delay(100);
    }
}

void Buzzer_StartTone(void)
{
    Buzzer_Beep(60);
}

void Buzzer_StopTone(void)
{
    Buzzer_Beep(60);
}

void Buzzer_AbnormalTone(void)
{
    Buzzer_AlarmPattern();
}

void Buzzer_StartupTone(void)
{
    Buzzer_Beep(80);
}
