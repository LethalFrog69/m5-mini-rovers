#pragma once
#include "stm32f0xx_hal.h"

#define ADC_OVERSAMPLE_LOG2 3U  // 2^3 = 8 burst samples per 10 ms loop tick

void Battery_ADC_Init(void);
void Battery_ADC_Update(void);
