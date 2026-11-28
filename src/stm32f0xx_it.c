#include "stm32f0xx_hal.h"
#include "i2c_slave.h"
#include "motor_pwm.h"

void SysTick_Handler(void) {
    HAL_IncTick();
}

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&hi2c1);
    HAL_I2C_ER_IRQHandler(&hi2c1);
}

void TIM14_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(&htim14, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_IT(&htim14, TIM_IT_UPDATE);
        Motor_PWM_TickISR();
    }
}
