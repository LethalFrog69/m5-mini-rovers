#include "stm32f0xx_hal.h"
#include "i2c_slave.h"
#include "motor_pwm.h"
#include "servo_pwm.h"

void SysTick_Handler(void) {
    HAL_IncTick();
}

#ifdef ROBOT_ROVERC_PRO

void I2C2_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&hi2c_slave);
    HAL_I2C_ER_IRQHandler(&hi2c_slave);
}

void TIM6_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(&htim6, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_IT(&htim6, TIM_IT_UPDATE);
        Servo_PWM_TickISR();
    }
}

#else

void I2C1_IRQHandler(void) {
    HAL_I2C_EV_IRQHandler(&hi2c_slave);
    HAL_I2C_ER_IRQHandler(&hi2c_slave);
}

void TIM14_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(&htim14, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_IT(&htim14, TIM_IT_UPDATE);
        Motor_PWM_TickISR();
    }
}

#endif
