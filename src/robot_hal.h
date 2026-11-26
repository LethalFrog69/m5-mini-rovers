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
  static constexpr float ROBOT_TURN_MAX_CMD = 28.0f;
  static constexpr float ROBOT_TURN_MIN_CMD = 13.0f;

  static M5HatBugC bugc;

  static inline int8_t _halClamp(int v) {
      if (v > 100) return 100;
      if (v < -100) return -100;
      return static_cast<int8_t>(v);
  }

  static inline bool robotBegin() {
      return bugc.begin(&Wire, BUGC_DEFAULT_I2C_ADDR, 0, 26, 400000U);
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
      bugc.setAllLedColor(leftRgb, rightRgb);
  }

  static inline float robotGetBaseVoltage() {
      uint16_t raw = bugc.getRawAdc12Bit();
      if (raw == 0 || raw == 0xFFFF) return -1.0f;
      return (static_cast<float>(raw) / 4095.0f * 3.3f) * 2.960784f;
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
  static constexpr float ROBOT_TURN_MAX_CMD = 42.0f;
  static constexpr float ROBOT_TURN_MIN_CMD = 17.0f;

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
