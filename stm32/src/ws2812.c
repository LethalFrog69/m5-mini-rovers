#ifndef ROBOT_ROVERC_PRO
#include "ws2812.h"
#include "board_pins.h"

#define NOP1()  __asm volatile("nop")
#define NOP4()  do { NOP1(); NOP1(); NOP1(); NOP1(); } while (0)
#define NOP8()  do { NOP4(); NOP4(); } while (0)
#define NOP12() do { NOP8(); NOP4(); } while (0)
#define NOP22() do { NOP12(); NOP8(); NOP1(); NOP1(); } while (0)
#define NOP32() do { NOP12(); NOP12(); NOP8(); } while (0)
#define NOP36() do { NOP32(); NOP4(); } while (0)

static void ws2812_set_output(void) {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin   = WS2812_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(WS2812_PORT, &gpio);
    WS2812_PORT->BRR = WS2812_PIN;
}

static void ws2812_set_analog(void) {
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = WS2812_PIN;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(WS2812_PORT, &gpio);
}

static void ws2812_send_24(uint32_t grb) {
    for (uint8_t bit = 0; bit < 24U; bit++) {
        if (grb & (1UL << (23U - bit))) {
            WS2812_PORT->BSRR = WS2812_PIN;
            NOP32();
            WS2812_PORT->BRR = WS2812_PIN;
            NOP22();
        } else {
            WS2812_PORT->BSRR = WS2812_PIN;
            NOP12();
            WS2812_PORT->BRR = WS2812_PIN;
            NOP36();
        }
    }
}

void WS2812_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    uint32_t off[WS2812_NUM_LEDS] = {0, 0};
    WS2812_Show(off);
}

void WS2812_Show(const uint32_t grb[2]) {
    ws2812_set_output();
    for (volatile uint32_t d = 0; d < 650U; d++) {}

    __disable_irq();
    for (uint8_t i = 0; i < WS2812_NUM_LEDS; i++) {
        ws2812_send_24(grb[i]);
    }
    __enable_irq();

    // >280 us reset latch for WS2812C-2020 before releasing PA0 back to ADC analog mode
    for (volatile uint32_t d = 0; d < 3000U; d++) {}
    ws2812_set_analog();
}
#endif
