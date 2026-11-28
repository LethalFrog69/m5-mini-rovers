#include "motor_pwm.h"
#include "board_pins.h"
#include "registers.h"

TIM_HandleTypeDef htim14;
static uint8_t pwm_step = 0;
static int8_t  ramped_speed[4] = {0, 0, 0, 0};

void Motor_PWM_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM14_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    for (uint8_t i = 0; i < 4; i++) {
        gpio.Pin = MOTOR_PINS[i].ia_pin;
        HAL_GPIO_Init(MOTOR_PINS[i].ia_port, &gpio);
        gpio.Pin = MOTOR_PINS[i].ib_pin;
        HAL_GPIO_Init(MOTOR_PINS[i].ib_port, &gpio);
    }
    Motor_EmergencyStop();

    // 48 MHz / ((5 + 1) * (99 + 1)) = 80 kHz ISR -> 800 Hz 100-step PWM
    htim14.Instance               = TIM14;
    htim14.Init.Prescaler         = 5;
    htim14.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim14.Init.Period            = 99;
    htim14.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim14.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim14);

    HAL_NVIC_SetPriority(TIM14_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM14_IRQn);
    HAL_TIM_Base_Start_IT(&htim14);
}

void Motor_EmergencyStop(void) {
    for (uint8_t i = 0; i < 4; i++) {
        g_state.target_speed[i]  = 0;
        g_state.applied_speed[i] = 0;
        ramped_speed[i]          = 0;
        MOTOR_PINS[i].ia_port->BRR = MOTOR_PINS[i].ia_pin;
        MOTOR_PINS[i].ib_port->BRR = MOTOR_PINS[i].ib_pin;
    }
}

void Motor_Conditioning_Step(void) {
    uint8_t db   = g_state.deadband;
    uint8_t step = (g_state.slew_step == 0) ? 100 : g_state.slew_step;

    for (uint8_t i = 0; i < 4; i++) {
        int32_t tgt = g_state.target_speed[i];

        // 1. Deadband remapping: map [1..100] -> [db..100]
        if (tgt > 0 && db > 0) {
            tgt = db + ((tgt - 1) * (100 - db)) / 99;
        } else if (tgt < 0 && db > 0) {
            tgt = -db + ((tgt + 1) * (100 - db)) / 99;
        }

        // 2. Slew-rate limiter
        int32_t cur = ramped_speed[i];
        if (cur < tgt) {
            cur += step;
            if (cur > tgt) cur = tgt;
        } else if (cur > tgt) {
            cur -= step;
            if (cur < tgt) cur = tgt;
        }
        ramped_speed[i] = (int8_t)cur;

        // 3. Battery voltage feed-forward (integer math for Cortex-M0)
        // Divider scale: 4095 / (20 * 3.3V * 2.960784) ~= 20.955 -> (vnom_20x * 21)
        int32_t out = cur;
        if (g_state.vcomp_en && g_state.battery_adc > 500) {
            int32_t target_adc = (int32_t)g_state.vnom_20x * 21;
            out = (out * target_adc) / g_state.battery_adc;
            if (out > 100)  out = 100;
            if (out < -100) out = -100;
        }

        g_state.applied_speed[i] = (int8_t)out;
    }
}

void Motor_PWM_TickISR(void) {
    pwm_step++;
    if (pwm_step >= 100) pwm_step = 0;

    for (uint8_t i = 0; i < 4; i++) {
        int8_t spd = g_state.applied_speed[i];
        const MotorPinMap_t* p = &MOTOR_PINS[i];

        if (spd > 0) {
            p->ib_port->BRR = p->ib_pin;
            if (pwm_step < (uint8_t)spd) p->ia_port->BSRR = p->ia_pin;
            else                         p->ia_port->BRR  = p->ia_pin;
        } else if (spd < 0) {
            p->ia_port->BRR = p->ia_pin;
            if (pwm_step < (uint8_t)(-spd)) p->ib_port->BSRR = p->ib_pin;
            else                            p->ib_port->BRR  = p->ib_pin;
        } else {
            if (g_state.brake_mode) {
                p->ia_port->BSRR = p->ia_pin;
                p->ib_port->BSRR = p->ib_pin;
            } else {
                p->ia_port->BRR  = p->ia_pin;
                p->ib_port->BRR  = p->ib_pin;
            }
        }
    }
}
