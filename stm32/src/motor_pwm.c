#include "motor_pwm.h"
#include "board_pins.h"
#include "registers.h"

static int8_t ramped_speed[4] = {0, 0, 0, 0};

#ifdef ROBOT_ROVERC_PRO

static TIM_HandleTypeDef htim1;
static TIM_HandleTypeDef htim3;

static void apply_hw_pwm(void) {
    uint16_t pos_ccr[4];
    uint16_t neg_ccr[4];

    for (uint8_t i = 0; i < 4; i++) {
        int8_t spd = g_state.applied_speed[i];
        if (spd > 0) {
            uint32_t ccr = ((uint32_t)spd * 1000U) / 127U;
            if (ccr > 1000U) ccr = 1000U;
            pos_ccr[i] = (uint16_t)ccr;
            neg_ccr[i] = 0U;
        } else if (spd < 0) {
            uint32_t ccr = ((uint32_t)(-spd) * 1000U) / 127U;
            if (ccr > 1000U) ccr = 1000U;
            pos_ccr[i] = 0U;
            neg_ccr[i] = (uint16_t)ccr;
        } else if (g_state.brake_mode) {
            pos_ccr[i] = 1000U;
            neg_ccr[i] = 1000U;
        } else {
            pos_ccr[i] = 0U;
            neg_ccr[i] = 0U;
        }
    }

    // Exact stock RoverC-Pro hardware PWM channels:
    // M0: +PB5 (TIM3_CH2), -PB4 (TIM3_CH1)
    // M1: +PA10 (TIM1_CH3), -PA11 (TIM1_CH4)
    // M2: +PB1 (TIM3_CH4), -PB0 (TIM3_CH3)
    // M3: +PA8 (TIM1_CH1), -PA9 (TIM1_CH2)
    TIM3->CCR2 = pos_ccr[0];
    TIM3->CCR1 = neg_ccr[0];
    TIM1->CCR3 = pos_ccr[1];
    TIM1->CCR4 = neg_ccr[1];
    TIM3->CCR4 = pos_ccr[2];
    TIM3->CCR3 = neg_ccr[2];
    TIM1->CCR1 = pos_ccr[3];
    TIM1->CCR2 = neg_ccr[3];
}

void Motor_PWM_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_HIGH;

    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Alternate = GPIO_AF2_TIM1;
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin       = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;
    gpio.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOB, &gpio);

    // 48 MHz / ((47 + 1) * (999 + 1)) = 1 kHz hardware PWM
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode       = TIM_OCMODE_PWM1;
    oc.Pulse        = 0;
    oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode   = TIM_OCFAST_DISABLE;
    oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 47;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 999;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim1);

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = 47;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = 999;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim3);

    static const uint32_t channels[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
    for (uint8_t i = 0; i < 4; i++) {
        HAL_TIM_PWM_ConfigChannel(&htim1, &oc, channels[i]);
        HAL_TIM_PWM_ConfigChannel(&htim3, &oc, channels[i]);
        HAL_TIM_PWM_Start(&htim1, channels[i]);
        HAL_TIM_PWM_Start(&htim3, channels[i]);
    }
    __HAL_TIM_MOE_ENABLE(&htim1);

    Motor_EmergencyStop();
}

void Motor_EmergencyStop(void) {
    for (uint8_t i = 0; i < 4; i++) {
        g_state.target_speed[i]  = 0;
        g_state.applied_speed[i] = 0;
        ramped_speed[i]          = 0;
    }
    apply_hw_pwm();
}

void Motor_PWM_TickISR(void) {}

#else

TIM_HandleTypeDef htim14;
static uint8_t pwm_step = 0;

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

#endif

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
#ifdef ROBOT_ROVERC_PRO
    apply_hw_pwm();
#endif
}
