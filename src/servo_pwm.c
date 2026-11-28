#ifdef ROBOT_ROVERC_PRO
#include "servo_pwm.h"
#include "board_pins.h"
#include "registers.h"

TIM_HandleTypeDef htim6;
static uint16_t servo_tick = 0;

void Servo_PWM_Init(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = SERVO0_PIN | SERVO1_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    SERVO0_PORT->BRR = SERVO0_PIN;
    SERVO1_PORT->BRR = SERVO1_PIN;

    // 48 MHz / ((47 + 1) * (9 + 1)) = 100 kHz ISR (10 us resolution; 2000 ticks = 20 ms = 50 Hz)
    htim6.Instance               = TIM6;
    htim6.Init.Prescaler         = 47;
    htim6.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim6.Init.Period            = 9;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim6);

    HAL_NVIC_SetPriority(TIM6_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM6_IRQn);
    HAL_TIM_Base_Start_IT(&htim6);
}

void Servo_PWM_TickISR(void) {
    bool a0 = g_state.servo_active[0];
    bool a1 = g_state.servo_active[1];
    if (!a0 && !a1) {
        SERVO0_PORT->BRR = SERVO0_PIN;
        SERVO1_PORT->BRR = SERVO1_PIN;
        servo_tick = 0U;
        return;
    }

    if (servo_tick == 0U) {
        if (a0 && g_state.servo_pulse_ticks[0] >= 50U) {
            SERVO0_PORT->BSRR = SERVO0_PIN;
        }
        if (a1 && g_state.servo_pulse_ticks[1] >= 50U) {
            SERVO1_PORT->BSRR = SERVO1_PIN;
        }
    } else {
        if (!a0 || servo_tick >= g_state.servo_pulse_ticks[0]) {
            SERVO0_PORT->BRR = SERVO0_PIN;
        }
        if (!a1 || servo_tick >= g_state.servo_pulse_ticks[1]) {
            SERVO1_PORT->BRR = SERVO1_PIN;
        }
    }

    servo_tick++;
    if (servo_tick >= 2000U) {
        servo_tick = 0U;
    }
}

void Servo_PWM_UpdateIdle(void) {
    if (g_state.servo_idle_ds == 0U) return;
    uint32_t timeout_ms = (uint32_t)g_state.servo_idle_ds * 100U;
    uint32_t now = HAL_GetTick();

    for (uint8_t ch = 0; ch < 2U; ch++) {
        if (g_state.servo_active[ch] && (now - g_state.servo_last_ms[ch]) >= timeout_ms) {
            g_state.servo_active[ch] = false;
            if (ch == 0U) SERVO0_PORT->BRR = SERVO0_PIN;
            else          SERVO1_PORT->BRR = SERVO1_PIN;
        }
    }
}
#endif
