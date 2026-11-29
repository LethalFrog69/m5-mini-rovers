#pragma once
#include <Arduino.h>
#include <Wire.h>

#if defined(ROBOT_BUGC2)
  #include <M5HatBugC.h>

  static const char* ROBOT_NAME    = "BugC2";
  static const char* ROBOT_AP_SSID = "BugC2";
  static const char* ROBOT_AP_PASS = "bugc1234";
  static constexpr bool ROBOT_HAS_SERVOS    = false;
  static constexpr bool ROBOT_HAS_LEDS      = true;
  static constexpr bool ROBOT_HAS_BASE_BATT = true;
  static constexpr uint8_t ROBOT_STM32_BOARD_ID = 0x42; // 'B'
  static constexpr float ROBOT_TURN_MAX_CMD = 28.0f;
  static constexpr float ROBOT_TURN_MIN_CMD = 13.0f;
  static constexpr float ROBOT_IMPACT_G = 2.8f;
  static constexpr float ROBOT_HH_KP = 0.85f;
  static constexpr float ROBOT_HH_KD = 0.06f;
  static constexpr float ROBOT_HH_MAX_Z = 18.0f;
  static constexpr float ROBOT_MANUAL_YAW_RATE_PER_Z = 4.0f;
  static constexpr float ROBOT_MANUAL_YAW_MAX_DPS = 160.0f;
  static constexpr float ROBOT_MANUAL_YAW_DAMP = 0.22f;
  static constexpr uint8_t ROBOT_DEFAULT_SLEW = 15;

  static M5HatBugC bugc;

  static inline int8_t _halClamp(int v) {
      if (v > 100) return 100;
      if (v < -100) return -100;
      return static_cast<int8_t>(v);
  }

  static inline bool robotBegin() {
      return bugc.begin(&Wire, BUGC_DEFAULT_I2C_ADDR, 0, 26, 100000U);
  }

  static inline void robotSetSpeed(int8_t x, int8_t y, int8_t z) {
      // Scale translation when rotating so combined motor speeds stay balanced
      int sx = x, sy = y, sz = z;
      if (sz != 0) {
          sx = sx * (100 - abs(sz)) / 100;
          sy = sy * (100 - abs(sz)) / 100;
      }
      // Matches M5HatBugC::move() polarity:
      // Forward (+y): (+, -, +, -), Right (+x): (+, +, -, -), CW (+z): (+, +, +, +)
      int8_t m0 = _halClamp( sy + sx + sz);
      int8_t m1 = _halClamp(-sy + sx + sz);
      int8_t m2 = _halClamp( sy - sx + sz);
      int8_t m3 = _halClamp(-sy - sx + sz);
      bugc.setAllMotorSpeed(m0, m1, m2, m3);
  }

  static inline void robotSetServo(uint8_t, uint8_t) {}

  static inline void robotSetLeds(uint32_t leftRgb, uint32_t rightRgb) {
      // M5HatBugC idx 0 (LED1) is on physical right and idx 1 (LED2) is on physical left
      bugc.setAllLedColor(rightRgb, leftRgb);
  }

  static inline float robotGetBaseVoltage() {
      for (int attempt = 0; attempt < 2; attempt++) {
          Wire.beginTransmission(BUGC_DEFAULT_I2C_ADDR);
          Wire.write(BUGC_ADC_12BIT_REG);
          if (Wire.endTransmission(false) == 0 &&
              Wire.requestFrom((uint8_t)BUGC_DEFAULT_I2C_ADDR, (uint8_t)2) == 2) {
              uint8_t lo = Wire.read();
              uint8_t hi = Wire.read();
              uint16_t raw = static_cast<uint16_t>(lo | (hi << 8));
              if (raw > 0 && raw <= 4095) {
                  return (static_cast<float>(raw) / 4095.0f * 3.3f) * 2.960784f;
              }
          }
          delay(2);
      }
      return -1.0f;
  }

#else
  // Default: ROBOT_ROVERC_PRO
  #include <M5_RoverC.h>

  static const char* ROBOT_NAME    = "RoverC-Pro";
  static const char* ROBOT_AP_SSID = "RoverC-Pro";
  static const char* ROBOT_AP_PASS = "rover1234";
  static constexpr bool ROBOT_HAS_SERVOS    = true;
  static constexpr bool ROBOT_HAS_LEDS      = false;
  static constexpr bool ROBOT_HAS_BASE_BATT = false;
  static constexpr uint8_t ROBOT_STM32_BOARD_ID = 0x52; // 'R'
  static constexpr float ROBOT_TURN_MAX_CMD = 42.0f;
  static constexpr float ROBOT_TURN_MIN_CMD = 17.0f;
  static constexpr float ROBOT_IMPACT_G = 2.2f;
  static constexpr float ROBOT_HH_KP = 1.3f;
  static constexpr float ROBOT_HH_KD = 0.08f;
  static constexpr float ROBOT_HH_MAX_Z = 30.0f;
  static constexpr float ROBOT_MANUAL_YAW_RATE_PER_Z = 0.0f;
  static constexpr float ROBOT_MANUAL_YAW_MAX_DPS = 0.0f;
  static constexpr float ROBOT_MANUAL_YAW_DAMP = 0.0f;
  static constexpr uint8_t ROBOT_DEFAULT_SLEW = 100;

  static M5_RoverC roverc;

  static inline bool robotBegin() {
      return roverc.begin(&Wire, 0, 26, ROVER_ADDRESS);
  }

  static inline void robotSetSpeed(int8_t x, int8_t y, int8_t z) {
      // M5_RoverC treats positive Z as CCW (left); negate so +Z = spin right (CW)
      roverc.setSpeed(x, y, static_cast<int8_t>(-z));
  }

  static inline void robotSetServo(uint8_t ch, uint8_t angle) {
      roverc.setServoAngle(ch, angle);
  }

  static inline void robotSetLeds(uint32_t, uint32_t) {}

  static inline float robotGetBaseVoltage() {
      return -1.0f;
  }
#endif

// Custom STM32 co-processor registers (firmware signature 0xFE == 0xA3)
static constexpr uint8_t STM32_I2C_ADDR      = 0x38;
static constexpr uint8_t STM32_REG_BRAKE     = 0x04;
static constexpr uint8_t STM32_REG_DEADBAND  = 0x05;
static constexpr uint8_t STM32_REG_SLEW      = 0x06;
static constexpr uint8_t STM32_REG_VCOMP     = 0x07;
static constexpr uint8_t STM32_REG_VNOM      = 0x08;
static constexpr uint8_t STM32_REG_ADC_FILT  = 0x09;
static constexpr uint8_t STM32_REG_FW_VER    = 0xFE;
static constexpr uint8_t STM32_CUSTOM_FW_SIG = 0xA3;
static constexpr uint8_t STM32_BOOT_FW_SIG   = 0xB0;

static inline bool robotReadReg8(uint8_t reg, uint8_t* val) {
    Wire.beginTransmission(STM32_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(STM32_I2C_ADDR, (uint8_t)1) != 1) return false;
    *val = Wire.read();
    return true;
}

static inline bool robotWriteReg8(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(STM32_I2C_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static inline uint8_t robotReadFwSig() {
    uint8_t ver = 0;
    return robotReadReg8(STM32_REG_FW_VER, &ver) ? ver : 0;
}

static inline bool robotDetectCustomFw() {
    return robotReadFwSig() == STM32_CUSTOM_FW_SIG;
}
