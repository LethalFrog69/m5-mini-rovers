#include "registers.h"
#include "bootloader_proto.h"
#include "stm32f0xx_hal.h"

DeviceState_t g_state;

void Registers_Init(void) {
    for (uint8_t i = 0; i < 4; i++) {
        g_state.target_speed[i]  = 0;
        g_state.applied_speed[i] = 0;
#ifndef ROBOT_ROVERC_PRO
        g_state.led_buf[i]       = 0;
#endif
    }
#ifdef ROBOT_ROVERC_PRO
    for (uint8_t i = 0; i < 2; i++) {
        g_state.servo_angle[i]        = 0xFF;
        g_state.servo_pulse_us[i]     = 0;
        g_state.servo_pulse_ticks[i]  = 0;
        g_state.servo_last_ms[i]      = 0;
        g_state.servo_pulse_hi_buf[i] = 0;
        g_state.servo_active[i]       = false;
    }
    g_state.servo_idle_ds    = 15; // 1.5 s auto-detach to save BAT
#else
    g_state.led_grb[0]       = 0;
    g_state.led_grb[1]       = 0;
    g_state.led_dirty        = false;
    g_state.servo_idle_ds    = 0;
#endif
    g_state.brake_mode       = 0;
    g_state.deadband         = 0;
    g_state.slew_step        = 100; // Instant by default
    g_state.vcomp_en         = 0;
    g_state.vnom_20x         = 74;  // 3.70 V nominal
    g_state.adc_filter_shift = 4;   // ~160 ms EMA time constant @ 100 Hz
    g_state.battery_adc      = 0;
    g_state.last_i2c_ms      = HAL_GetTick();
    g_state.bl_unlock_stage  = 0;
    g_state.enter_bootloader = false;
}

void Registers_WriteByte(uint8_t reg, uint8_t val) {
    g_state.last_i2c_ms = HAL_GetTick();

    if (reg != REG_BOOTLOADER) {
        g_state.bl_unlock_stage = 0;
    }

    if (reg <= REG_MOTOR_3) {
        int8_t spd = (int8_t)val;
        if (spd > 100)  spd = 100;
        if (spd < -100) spd = -100;
        g_state.target_speed[reg] = spd;
    } else if (reg == REG_BRAKE_MODE) {
        g_state.brake_mode = (val != 0) ? 1 : 0;
    } else if (reg == REG_DEADBAND) {
        g_state.deadband = (val > 60) ? 60 : val;
    } else if (reg == REG_SLEW_STEP) {
        g_state.slew_step = (val == 0) ? 1 : ((val > 100) ? 100 : val);
    } else if (reg == REG_VCOMP_EN) {
        g_state.vcomp_en = (val != 0) ? 1 : 0;
    } else if (reg == REG_VNOM_20X) {
        g_state.vnom_20x = val;
    } else if (reg == REG_ADC_FILTER) {
        g_state.adc_filter_shift = (val < 1) ? 1 : ((val > 7) ? 7 : val);
    } else if (reg == REG_SERVO_IDLE_DS) {
        g_state.servo_idle_ds = val;
#ifdef ROBOT_ROVERC_PRO
    } else if (reg >= REG_SERVO_ANGLE_0 && reg <= REG_SERVO_ANGLE_1) {
        uint8_t ch = reg - REG_SERVO_ANGLE_0;
        uint8_t angle = (val > 180) ? 180 : val;
        uint16_t pulse = (uint16_t)(500U + ((uint32_t)angle * 2000U) / 180U);
        g_state.servo_angle[ch]       = angle;
        g_state.servo_pulse_us[ch]    = pulse;
        g_state.servo_pulse_ticks[ch] = (uint8_t)(pulse / 10U);
        g_state.servo_active[ch]      = true;
        g_state.servo_last_ms[ch]     = HAL_GetTick();
    } else if (reg >= REG_SERVO_PULSE_0_HI && reg <= REG_SERVO_PULSE_1_LO) {
        uint8_t idx = reg - REG_SERVO_PULSE_0_HI;
        uint8_t ch  = idx >> 1;
        if ((idx & 1U) == 0U) {
            g_state.servo_pulse_hi_buf[ch] = val;
        } else {
            uint16_t pulse = ((uint16_t)g_state.servo_pulse_hi_buf[ch] << 8) | val;
            if (pulse == 0U) {
                g_state.servo_pulse_us[ch]    = 0U;
                g_state.servo_pulse_ticks[ch] = 0U;
                g_state.servo_active[ch]      = false;
            } else {
                if (pulse < 500U)  pulse = 500U;
                if (pulse > 2500U) pulse = 2500U;
                g_state.servo_pulse_us[ch]    = pulse;
                g_state.servo_pulse_ticks[ch] = (uint8_t)(pulse / 10U);
                g_state.servo_angle[ch]       = (uint8_t)(((uint32_t)(pulse - 500U) * 180U) / 2000U);
                g_state.servo_active[ch]      = true;
                g_state.servo_last_ms[ch]     = HAL_GetTick();
            }
        }
#else
    } else if (reg >= REG_LED_CTRL && reg < (REG_LED_CTRL + 4)) {
        uint8_t offset = reg - REG_LED_CTRL;
        g_state.led_buf[offset] = val;
        if (offset == 3) {
            uint32_t grb = ((uint32_t)g_state.led_buf[2] << 16) |
                           ((uint32_t)g_state.led_buf[1] << 8) |
                           (uint32_t)g_state.led_buf[3];
            uint8_t idx = g_state.led_buf[0];
            if (idx == 0) {
                g_state.led_grb[0] = grb;
            } else if (idx == 1) {
                g_state.led_grb[1] = grb;
            } else {
                g_state.led_grb[0] = grb;
                g_state.led_grb[1] = grb;
            }
            g_state.led_dirty = true;
        }
#endif
    } else if (reg == REG_BOOTLOADER) {
        if (val == BL_UNLOCK_1) {
            g_state.bl_unlock_stage = 1U;
        } else if (val == BL_UNLOCK_2 && g_state.bl_unlock_stage == 1U) {
            g_state.enter_bootloader = true;
            g_state.bl_unlock_stage  = 0U;
        } else {
            g_state.bl_unlock_stage = 0U;
        }
    }
}

uint8_t Registers_ReadByte(uint8_t reg) {
    if (reg <= REG_MOTOR_3)        return (uint8_t)g_state.target_speed[reg];
    if (reg == REG_BRAKE_MODE)     return g_state.brake_mode;
    if (reg == REG_DEADBAND)       return g_state.deadband;
    if (reg == REG_SLEW_STEP)      return g_state.slew_step;
    if (reg == REG_VCOMP_EN)       return g_state.vcomp_en;
    if (reg == REG_VNOM_20X)       return g_state.vnom_20x;
    if (reg == REG_ADC_FILTER)     return g_state.adc_filter_shift;
    if (reg == REG_SERVO_IDLE_DS)  return g_state.servo_idle_ds;
#ifdef ROBOT_ROVERC_PRO
    if (reg >= REG_SERVO_ANGLE_0 && reg <= REG_SERVO_ANGLE_1) {
        return g_state.servo_angle[reg - REG_SERVO_ANGLE_0];
    }
    if (reg >= REG_SERVO_PULSE_0_HI && reg <= REG_SERVO_PULSE_1_LO) {
        uint8_t idx = reg - REG_SERVO_PULSE_0_HI;
        uint8_t ch  = idx >> 1;
        return (idx & 1U) ? (uint8_t)(g_state.servo_pulse_us[ch] & 0xFFU)
                          : (uint8_t)(g_state.servo_pulse_us[ch] >> 8);
    }
#else
    if (reg == REG_ADC_8BIT)       return (uint8_t)((g_state.battery_adc >> 4) & 0xFF);
#endif
    if (reg == REG_ADC_12BIT_LOW)  return (uint8_t)(g_state.battery_adc & 0xFF);
    if (reg == REG_ADC_12BIT_HIGH) return (uint8_t)((g_state.battery_adc >> 8) & 0xFF);
    if (reg >= REG_APPLIED_0 && reg <= REG_APPLIED_3) {
        return (uint8_t)g_state.applied_speed[reg - REG_APPLIED_0];
    }
    if (reg == REG_FW_VERSION)     return 0xA3;
    return 0x00;
}
