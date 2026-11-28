#pragma once
#include "stm32f0xx_hal.h"

extern I2C_HandleTypeDef hi2c_slave;
void I2C_Slave_Init(void);
