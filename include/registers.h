#pragma once
#include <stdint.h>
#include <stdbool.h>

// Writable command & tuning registers
#define REG_MOTOR_0         0x00
#define REG_MOTOR_1         0x01
#define REG_MOTOR_2         0x02
#define REG_MOTOR_3         0x03
#define REG_BRAKE_MODE      0x04  // 0 = Coast (IA=0,IB=0), 1 = Active Brake (IA=1,IB=1)
#define REG_DEADBAND        0x05  // 0..60 (% minimum duty cycle for non-zero speed)
#define REG_SLEW_STEP       0x06  // 1..100 (max % duty change per 10ms tick)
#define REG_VCOMP_EN        0x07  // 0 = Off, 1 = Battery voltage feed-forward enabled
#define REG_VNOM_20X        0x08  // Nominal voltage * 20 (default 74 = 3.70V)
#define REG_ADC_FILTER      0x09  // 1..7 (EMA filter shift; default 4 -> ~160ms tau)
#define REG_LED_CTRL        0x10  // 4-byte burst (0x10..0x13): [idx, R, G, B]

// Read-only telemetry & diagnostics (matches M5HatBugC register map)
#define REG_ADC_8BIT        0x20  // Smoothed 8-bit Battery ADC (battery_adc >> 4)
#define REG_ADC_12BIT_LOW   0x30  // Smoothed 12-bit Battery ADC LSB
#define REG_ADC_12BIT_HIGH  0x31  // Smoothed 12-bit Battery ADC MSB
#define REG_APPLIED_0       0x40  // Post-curve applied speed M0..M3 (0x40..0x43)
#define REG_APPLIED_3       0x43
#define REG_FW_VERSION      0xFE  // Custom firmware signature

typedef struct {
    volatile int8_t   target_speed[4];
    volatile int8_t   applied_speed[4];
    volatile uint8_t  brake_mode;
    volatile uint8_t  deadband;
    volatile uint8_t  slew_step;
    volatile uint8_t  vcomp_en;
    volatile uint8_t  vnom_20x;
    volatile uint8_t  adc_filter_shift;
    volatile uint8_t  led_buf[4];
    volatile uint32_t led_grb[2];
    volatile bool     led_dirty;
    volatile uint16_t battery_adc;
    volatile uint32_t last_i2c_ms;
} DeviceState_t;

extern DeviceState_t g_state;

void    Registers_Init(void);
void    Registers_WriteByte(uint8_t reg, uint8_t val);
uint8_t Registers_ReadByte(uint8_t reg);
