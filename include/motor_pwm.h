#pragma once
#include "stm32f0xx_hal.h"

extern TIM_HandleTypeDef htim14;
void Motor_PWM_Init(void);
void Motor_PWM_TickISR(void);
void Motor_Conditioning_Step(void);
void Motor_EmergencyStop(void);
