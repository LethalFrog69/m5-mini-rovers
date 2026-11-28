#pragma once
#include "stm32f0xx_hal.h"

#ifdef ROBOT_ROVERC_PRO

// I2C2 Slave Pins (Verified on RoverC-Pro STM32F030C8T6)
#define I2C_INSTANCE        I2C2
#define I2C_SLAVE_ADDR      (0x38 << 1)
#define I2C_SCL_PIN         GPIO_PIN_10  // PB10
#define I2C_SDA_PIN         GPIO_PIN_11  // PB11
#define I2C_GPIO_PORT       GPIOB
#define I2C_GPIO_AF         GPIO_AF1_I2C2
#define I2C_TIMING_REG      0x20303E5DU  // 48 MHz PCLK1 (stock TIMINGR)
#define I2C_IRQ_NUM         I2C2_IRQn

// Servo Outputs (50 Hz via TIM6 10us ISR)
#define SERVO0_PORT         GPIOB
#define SERVO0_PIN          GPIO_PIN_12
#define SERVO1_PORT         GPIOB
#define SERVO1_PIN          GPIO_PIN_13

#else

// I2C1 Slave Pins (BugC2 STM32F030F4P6)
#define I2C_INSTANCE        I2C1
#define I2C_SLAVE_ADDR      (0x38 << 1)
#define I2C_SCL_PIN         GPIO_PIN_9   // PA9
#define I2C_SDA_PIN         GPIO_PIN_10  // PA10
#define I2C_GPIO_PORT       GPIOA
#define I2C_GPIO_AF         GPIO_AF4_I2C1
#define I2C_TIMING_REG      0x0000020BU  // 400 kHz Fast-Mode @ 8 MHz HSI
#define I2C_IRQ_NUM         I2C1_IRQn

// Multiplexed Battery ADC + WS2812C-2020 LED Pin (SCH_BugC2_V1.0.pdf)
// PA0 connects to WS2812C DI directly and to 100K/51K battery divider via 330R R11
#define BAT_ADC_PORT        GPIOA
#define BAT_ADC_PIN         GPIO_PIN_0
#define BAT_ADC_CHANNEL     ADC_CHANNEL_0

#define WS2812_PORT         GPIOA
#define WS2812_PIN          GPIO_PIN_0
#define WS2812_NUM_LEDS     2U

// Motor H-Bridge Pin Descriptor
typedef struct {
    GPIO_TypeDef* ia_port;
    uint16_t      ia_pin;
    GPIO_TypeDef* ib_port;
    uint16_t      ib_pin;
} MotorPinMap_t;

// Verified against SCH_BugC2_V1.0.pdf & M5Hat-BugC-Internal-FW (+speed PWMs ia, ib=0)
// Note: PA13 (SWDIO) and PA14 (SWCLK) are reserved for SWD debugging
static const MotorPinMap_t MOTOR_PINS[4] = {
    { GPIOA, GPIO_PIN_3, GPIOA, GPIO_PIN_4 }, // Motor 0 (U1/P1): IA=PA3, IB=PA4
    { GPIOB, GPIO_PIN_1, GPIOA, GPIO_PIN_2 }, // Motor 1 (U2/P2): IA=PB1, IB=PA2
    { GPIOA, GPIO_PIN_1, GPIOA, GPIO_PIN_7 }, // Motor 2 (U4/P3): IA=PA1, IB=PA7
    { GPIOA, GPIO_PIN_6, GPIOA, GPIO_PIN_5 }, // Motor 3 (U5/P4): IA=PA6, IB=PA5
};

#endif
