#pragma once
#include <stddef.h>
#include <stdint.h>

// Must stay on Channel 1 so Wi-Fi AP Web UI (192.168.4.1) and ESP-NOW coexist
static constexpr uint8_t  RC_WIFI_CHANNEL  = 1;
static constexpr uint16_t RC_MAGIC         = 0x4D35; // "M5"
static constexpr uint8_t  RC_PKT_CMD       = 1;
static constexpr uint8_t  RC_PKT_TELEM     = 2;

static constexpr uint8_t RC_TARGET_ROVERC  = 1;
static constexpr uint8_t RC_TARGET_BUGC2   = 2;

static const uint8_t RC_BROADCAST_MAC[6]   = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// Discrete one-shot action flags (edge-triggered by action_id on receiver)
static constexpr uint8_t RC_FLAG_ESTOP      = (1U << 0);
static constexpr uint8_t RC_FLAG_AUX_TOGGLE = (1U << 1); // Gripper (RoverC) / LEDs (BugC2)
static constexpr uint8_t RC_FLAG_HH_TOGGLE    = (1U << 2); // Heading hold toggle
static constexpr uint8_t RC_FLAG_CAL_IMU      = (1U << 3); // Calibrate/zero IMU
static constexpr uint8_t RC_FLAG_TURN_LEFT_90  = (1U << 4); // Closed-loop IMU turn -90 deg
static constexpr uint8_t RC_FLAG_TURN_RIGHT_90 = (1U << 5); // Closed-loop IMU turn +90 deg
static constexpr uint8_t RC_FLAG_TURN_180      = (1U << 6); // Closed-loop IMU turn +180 deg

// Robot telemetry status bits
static constexpr uint8_t RC_STAT_BASE_OK    = (1U << 0);
static constexpr uint8_t RC_STAT_CUSTOM_A3  = (1U << 1);
static constexpr uint8_t RC_STAT_HH_ON      = (1U << 2);
static constexpr uint8_t RC_STAT_TRIPPED    = (1U << 3);
static constexpr uint8_t RC_STAT_CHARGING   = (1U << 4);
static constexpr uint8_t RC_STAT_TURNING    = (1U << 5); // Closed-loop auto-turn active

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  type;         // RC_PKT_CMD
    uint8_t  target_id;    // RC_TARGET_ROVERC or RC_TARGET_BUGC2
    uint16_t seq;
    int8_t   x;            // -100..+100 strafe right
    int8_t   y;            // -100..+100 forward
    int8_t   z;            // -100..+100 rotate clockwise
    uint8_t  action_id;    // Increments per button event
    uint8_t  action_flags; // RC_FLAG_*
    uint16_t crc16;
} RcCmdPacket;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  type;         // RC_PKT_TELEM
    uint8_t  robot_id;     // RC_TARGET_ROVERC or RC_TARGET_BUGC2
    int8_t   battery_pct;  // 0..100
    uint8_t  flags;        // RC_STAT_*
    int16_t  base_mv;      // BugC2 16340 mV (-1 if N/A)
    int16_t  heading_10x;  // Heading deg * 10
    int16_t  tilt_10x;     // Tilt deg * 10
    uint8_t  servo0;       // Gripper angle (0..180)
    uint8_t  reserved;
    uint16_t crc16;
} RcTelemPacket;

static inline uint16_t rcCrc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}
