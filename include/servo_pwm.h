#pragma once
#include "stm32f0xx_hal.h"

#ifdef ROBOT_ROVERC_PRO
extern TIM_HandleTypeDef htim6;
void Servo_PWM_Init(void);
void Servo_PWM_TickISR(void);
void Servo_PWM_UpdateIdle(void);
#endif
