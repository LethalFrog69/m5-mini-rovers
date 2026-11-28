#include "stm32f0xx_hal.h"
#include "board_pins.h"
#include "bootloader_proto.h"
#include "registers.h"
#include "i2c_slave.h"
#include "motor_pwm.h"
#ifdef ROBOT_ROVERC_PRO
  #include "servo_pwm.h"
#else
  #include "battery_adc.h"
  #include "ws2812.h"
#endif

#define FAILSAFE_TIMEOUT_MS 700U

#ifdef APP_FLASH_OFFSET
#ifdef ROBOT_ROVERC_PRO
  #define APP_BOARD_ID BOARD_ID_ROVERC_PRO
#else
  #define APP_BOARD_ID BOARD_ID_BUGC2
#endif

// Placed immediately after .isr_vector at 0x080008C0; patched post-build by stamp_app.py
__attribute__((section(".app_meta"), used))
const AppMeta_t g_app_meta = {
    APP_META_MAGIC,
    APP_BOARD_ID,
    APP_FW_SIG,
    0U,
    0U,
    0U
};

static void Remap_VectorTable_To_SRAM(void) {
    volatile uint32_t *ram_vt   = (volatile uint32_t *)0x20000000U;
    const uint32_t    *flash_vt = (const uint32_t *)APP_FLASH_OFFSET;
    for (uint32_t i = 0; i < 48U; i++) {
        ram_vt[i] = flash_vt[i];
    }
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_SYSCFG_REMAPMEMORY_SRAM();
    __enable_irq();
}
#endif

static void SystemClock_48MHz_Config(void) {
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState            = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLMUL          = RCC_PLL_MUL12; // 8 MHz / 2 * 12 = 48 MHz
    osc.PLL.PREDIV          = RCC_PREDIV_DIV1;
    HAL_RCC_OscConfig(&osc);

    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_1);
}

int main(void) {
#ifdef APP_FLASH_OFFSET
    Remap_VectorTable_To_SRAM();
#endif

    HAL_Init();
    SystemClock_48MHz_Config();

    Registers_Init();
#ifdef ROBOT_ROVERC_PRO
    Servo_PWM_Init();
#else
    WS2812_Init();
    Battery_ADC_Init();
#endif
    Motor_PWM_Init();
    I2C_Slave_Init();

#ifndef ROBOT_ROVERC_PRO
    uint8_t adc_skip_ticks = 0;
#endif

    while (1) {
#ifdef ROBOT_ROVERC_PRO
        Servo_PWM_UpdateIdle();
#else
        // 1. Service WS2812C LED updates outside ISRs, then let PA0 RC settle before ADC
        if (g_state.led_dirty) {
            uint32_t grb_copy[WS2812_NUM_LEDS];
            __disable_irq();
            g_state.led_dirty = false;
            for (uint8_t i = 0; i < WS2812_NUM_LEDS; i++) {
                grb_copy[i] = g_state.led_grb[i];
            }
            __enable_irq();
            WS2812_Show(grb_copy);
            adc_skip_ticks = 2U;
        } else if (adc_skip_ticks > 0U) {
            adc_skip_ticks--;
        } else {
            // 2. Sample and smooth battery voltage before running voltage compensation
            Battery_ADC_Update();
        }
#endif

        if (g_state.enter_bootloader) {
            Motor_EmergencyStop();
#ifdef ROBOT_ROVERC_PRO
            HAL_TIM_Base_Stop_IT(&htim6);
            SERVO0_PORT->BRR = SERVO0_PIN;
            SERVO1_PORT->BRR = SERVO1_PIN;
#endif
            HAL_Delay(20);
            __disable_irq();
            *(volatile uint32_t *)BL_MAGIC_ADDR = BL_ENTER_MAGIC;
            NVIC_SystemReset();
        }

        // Hardware failsafe: stop motors if ESP32 host stops communicating
        if ((HAL_GetTick() - g_state.last_i2c_ms) > FAILSAFE_TIMEOUT_MS) {
            Motor_EmergencyStop();
        } else {
            // Apply live-tunable deadband, slew ramp, and voltage compensation
            Motor_Conditioning_Step();
        }

        HAL_Delay(10);
    }
}
