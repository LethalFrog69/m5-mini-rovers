#pragma once
#include "stm32f0xx_hal.h"

#ifndef ROBOT_ROVERC_PRO
extern TIM_HandleTypeDef htim14;
#endif
void Motor_PWM_Init(void);
void Motor_PWM_TickISR(void);
void Motor_Conditioning_Step(void);
void Motor_EmergencyStop(void);
