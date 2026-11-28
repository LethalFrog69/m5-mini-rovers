#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "bootloader_proto.h"

// Writable command & tuning registers
#define REG_MOTOR_0         0x00
#define REG_MOTOR_1         0x01
#define REG_MOTOR_2         0x02
#define REG_MOTOR_3         0x03
#define REG_BRAKE_MODE      0x04  // 0 = Coast, 1 = Active Short-Brake
#define REG_DEADBAND        0x05  // 0..60 (% minimum duty cycle for non-zero speed)
#define REG_SLEW_STEP       0x06  // 1..100 (max % duty change per 10ms tick)
#define REG_VCOMP_EN        0x07  // 0 = Off, 1 = Battery voltage feed-forward enabled
#define REG_VNOM_20X        0x08  // Nominal voltage * 20 (default 74 = 3.70V)
#define REG_ADC_FILTER      0x09  // 1..7 (EMA filter shift; default 4 -> ~160ms tau)
#define REG_SERVO_IDLE_DS   0x0A  // RoverC-Pro servo idle auto-detach (x100 ms; 0 = hold)

#ifdef ROBOT_ROVERC_PRO
  #define REG_SERVO_ANGLE_0    0x10
  #define REG_SERVO_ANGLE_1    0x11
  #define REG_SERVO_PULSE_0_HI 0x20
  #define REG_SERVO_PULSE_1_LO 0x23
#else
  #define REG_LED_CTRL         0x10  // 4-byte burst (0x10..0x13): [idx, R, G, B]
  #define REG_ADC_8BIT         0x20  // Smoothed 8-bit Battery ADC (battery_adc >> 4)
#endif

// Read-only telemetry & diagnostics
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
    volatile uint8_t  servo_idle_ds;
#ifdef ROBOT_ROVERC_PRO
    volatile uint8_t  servo_angle[2];
    volatile uint16_t servo_pulse_us[2];
    volatile uint8_t  servo_pulse_ticks[2];
    volatile uint32_t servo_last_ms[2];
    volatile uint8_t  servo_pulse_hi_buf[2];
    volatile bool     servo_active[2];
#else
    volatile uint8_t  led_buf[4];
    volatile uint32_t led_grb[2];
    volatile bool     led_dirty;
#endif
    volatile uint16_t battery_adc;
    volatile uint32_t last_i2c_ms;
    volatile uint8_t  bl_unlock_stage;
    volatile bool     enter_bootloader;
} DeviceState_t;

extern DeviceState_t g_state;

void    Registers_Init(void);
void    Registers_WriteByte(uint8_t reg, uint8_t val);
uint8_t Registers_ReadByte(uint8_t reg);
