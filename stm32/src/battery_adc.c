#ifndef ROBOT_ROVERC_PRO
#include "battery_adc.h"
#include "board_pins.h"
#include "registers.h"

static ADC_HandleTypeDef hadc;
static uint32_t filtered_adc = 0;
static uint8_t  active_shift = 4;
static bool     filter_primed = false;

void Battery_ADC_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_ADC1_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = BAT_ADC_PIN;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(BAT_ADC_PORT, &gpio);

    hadc.Instance                   = ADC1;
    hadc.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc.Init.ScanConvMode          = ADC_SCAN_DIRECTION_FORWARD;
    hadc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    hadc.Init.LowPowerAutoWait      = DISABLE;
    hadc.Init.LowPowerAutoPowerOff  = DISABLE;
    hadc.Init.ContinuousConvMode    = DISABLE;
    hadc.Init.DiscontinuousConvMode = DISABLE;
    hadc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc.Init.DMAContinuousRequests = DISABLE;
    hadc.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(&hadc);

    HAL_ADCEx_Calibration_Start(&hadc);

    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel      = BAT_ADC_CHANNEL;
    ch.Rank         = ADC_RANK_CHANNEL_NUMBER;
    ch.SamplingTime = ADC_SAMPLETIME_239CYCLES_5; // Long sample time stabilizes high-Z divider on PA0
    HAL_ADC_ConfigChannel(&hadc, &ch);
}

void Battery_ADC_Update(void) {
    uint32_t sum = 0;
    const uint8_t count = (1U << ADC_OVERSAMPLE_LOG2);

    for (uint8_t i = 0; i < count; i++) {
        HAL_ADC_Start(&hadc);
        if (HAL_ADC_PollForConversion(&hadc, 2) == HAL_OK) {
            sum += HAL_ADC_GetValue(&hadc);
        }
    }
    HAL_ADC_Stop(&hadc);

    uint32_t sample = sum >> ADC_OVERSAMPLE_LOG2;
    uint8_t  shift  = g_state.adc_filter_shift;

    if (!filter_primed) {
        active_shift  = shift;
        filtered_adc  = sample << active_shift;
        filter_primed = true;
    } else {
        // Rescale accumulator cleanly if user tunes REG_ADC_FILTER live over I2C
        if (shift != active_shift) {
            uint32_t current_val = filtered_adc >> active_shift;
            active_shift = shift;
            filtered_adc = current_val << active_shift;
        }
        filtered_adc = filtered_adc - (filtered_adc >> active_shift) + sample;
    }

    g_state.battery_adc = (uint16_t)(filtered_adc >> active_shift);
}
#endif
