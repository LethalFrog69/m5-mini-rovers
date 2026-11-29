#include <Arduino.h>
#include <M5Unified.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "rc_protocol.h"

// M5Stack Atom JoyStick hardware (AtomS3)
static constexpr uint8_t JOY_I2C_ADDR  = 0x59;
static constexpr uint8_t JOY_SDA_PIN   = 38;
static constexpr uint8_t JOY_SCL_PIN   = 39;
static constexpr uint8_t JOY_BUZZ_PIN  = 5;

static constexpr uint8_t REG_LX        = 0x00;
static constexpr uint8_t REG_LY        = 0x02;
static constexpr uint8_t REG_RX        = 0x20;
static constexpr uint8_t REG_RY        = 0x22;
static constexpr uint8_t REG_BAT_1     = 0x60;
static constexpr uint8_t REG_BAT_2     = 0x62;
static constexpr uint8_t REG_BTN_BASE  = 0x70; // 0=L shoulder, 1=R shoulder, 2=L stick, 3=R stick
static constexpr uint8_t REG_JOY_FW    = 0xFE;

static uint16_t centerLX = 2048, centerLY = 2048, centerRX = 2048, centerRY = 2048;
static uint16_t rawLX = 2048, rawLY = 2048, rawRX = 2048, rawRY = 2048;
static float joyBat1V = 0.0f;
static float joyBat2V = 0.0f;
static float joyBatV = 0.0f;
static uint8_t joyFwVer = 0;
static bool joyI2cOk = false;

static bool btnRaw[4] = {false, false, false, false};
static bool btnPrev[4] = {false, false, false, false};

static uint8_t activeTarget = RC_TARGET_BUGC2;
static const uint8_t speedCaps[3] = {20, 50, 90};
static uint8_t speedCapIdx = 1; // default 50%
static bool autoPickedTarget = false;

static uint16_t cmdSeq = 0;
static uint8_t actionId = 1;
static uint8_t pendingFlags = 0;
static uint8_t pendingRepeat = 0;

static int8_t outX = 0, outY = 0, outZ = 0;
static uint32_t lastSendMs = 0;
static uint32_t lastDrawMs = 0;
static uint32_t lastBatMs = 0;
static uint32_t lastLogMs = 0;

static volatile uint16_t txOkCount = 0;
static volatile uint16_t txFailCount = 0;
static uint32_t maxLoopUs = 0;
static uint32_t maxI2cUs = 0;
static uint32_t maxDrawUs = 0;

struct RobotLink {
    RcTelemPacket telem;
    uint8_t mac[6];
    bool hasMac;
    bool peerAdded;
    uint32_t lastRxMs;
    bool prevTripped;
};

static portMUX_TYPE telemMux = portMUX_INITIALIZER_UNLOCKED;
static RobotLink robotLinks[2] = {};
static RcTelemPacket rxTelemBuf = {};
static uint8_t rxTelemMac[6] = {};
static volatile uint8_t rxTelemSlot = 0xFF;

static inline bool readRegU16(uint8_t reg, uint16_t* out) {
    Wire.beginTransmission(JOY_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(JOY_I2C_ADDR, (uint8_t)2) != 2) return false;
    uint8_t lo = Wire.read();
    uint8_t hi = Wire.read();
    *out = (uint16_t)lo | ((uint16_t)hi << 8);
    return true;
}

static inline bool readRegU8(uint8_t reg, uint8_t* out) {
    Wire.beginTransmission(JOY_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(JOY_I2C_ADDR, (uint8_t)1) != 1) return false;
    *out = Wire.read();
    return true;
}

static void beep(uint16_t freq, uint16_t durMs) {
    tone(JOY_BUZZ_PIN, freq, durMs);
}

static void calibrateSticks() {
    uint32_t sLX = 0, sLY = 0, sRX = 0, sRY = 0;
    uint8_t okCnt = 0;
    for (uint8_t i = 0; i < 20; i++) {
        uint16_t a, b, c, d;
        if (readRegU16(REG_LX, &a) && readRegU16(REG_LY, &b) &&
            readRegU16(REG_RX, &c) && readRegU16(REG_RY, &d)) {
            sLX += a; sLY += b; sRX += c; sRY += d;
            okCnt++;
        }
        delay(5);
    }
    if (okCnt > 0) {
        centerLX = (uint16_t)(sLX / okCnt);
        centerLY = (uint16_t)(sLY / okCnt);
        centerRX = (uint16_t)(sRX / okCnt);
        centerRY = (uint16_t)(sRY / okCnt);
        joyI2cOk = true;
        Serial.printf("[JOY] Calibrated centers: LX=%u LY=%u RX=%u RY=%u\n",
                      centerLX, centerLY, centerRX, centerRY);
    } else {
        Serial.println("[JOY] WARNING: 0x59 not responding during calibration");
    }
}

static int8_t mapAxis(uint16_t raw, uint16_t center, int8_t sign, uint8_t scalePct, float expo = 0.0f) {
    int32_t delta = ((int32_t)raw - (int32_t)center) * sign;
    const int32_t deadband = 130;
    const int32_t fullSpan = 1600; // Hall sticks reach ~±1600..1800 rather than full ±2048
    if (abs(delta) <= deadband) return 0;
    float norm = (float)(abs(delta) - deadband) / (float)(fullSpan - deadband);
    if (norm > 1.0f) norm = 1.0f;
    float curved = (1.0f - expo) * norm + expo * norm * norm;
    int val = (int)lroundf(curved * (float)scalePct);
    if (delta < 0) val = -val;
    if (val > 100) val = 100;
    if (val < -100) val = -100;
    return (int8_t)val;
}

static void queueAction(uint8_t flag) {
    actionId++;
    if (actionId == 0) actionId = 1;
    pendingFlags |= flag;
    pendingRepeat = 3;
    Serial.printf("[JOY] t=%lu ACT id=%u flags=0x%02X tgt=%u\n",
                  (unsigned long)millis(), actionId, flag, activeTarget);
}

static void onEspNowSent(const esp_now_send_info_t*, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) txOkCount = txOkCount + 1;
    else txFailCount = txFailCount + 1;
}

static void onTelemRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (len != sizeof(RcTelemPacket)) return;
    RcTelemPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic != RC_MAGIC || pkt.type != RC_PKT_TELEM) return;
    if (pkt.robot_id != RC_TARGET_ROVERC && pkt.robot_id != RC_TARGET_BUGC2) return;
    if (pkt.crc16 != rcCrc16((const uint8_t*)&pkt, sizeof(pkt) - sizeof(pkt.crc16))) return;

    uint8_t slot = (pkt.robot_id == RC_TARGET_ROVERC) ? 0 : 1;
    portENTER_CRITICAL(&telemMux);
    memcpy(&rxTelemBuf, &pkt, sizeof(pkt));
    if (info && info->src_addr) {
        memcpy(rxTelemMac, info->src_addr, 6);
    } else {
        memset(rxTelemMac, 0, 6);
    }
    rxTelemSlot = slot;
    portEXIT_CRITICAL(&telemMux);
}

static void ensureRobotPeer(RobotLink& lk, const uint8_t* mac) {
    if (lk.hasMac && memcmp(lk.mac, mac, 6) == 0 && lk.peerAdded) return;
    memcpy(lk.mac, mac, 6);
    lk.hasMac = true;
    if (!esp_now_is_peer_exist(mac)) {
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, mac, 6);
        peer.channel = 0;
        peer.ifidx = WIFI_IF_STA;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
    }
    lk.peerAdded = esp_now_is_peer_exist(mac);
    Serial.printf("[JOY] Robot peer %02X:%02X:%02X:%02X:%02X:%02X (%s)\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  lk.peerAdded ? "UNI" : "ERR");
}

static void drawUi(bool force = false) {
    static uint8_t lastTarget = 0, lastCap = 255, lastOnline = 255, lastFlags = 255;
    static int8_t lastBat = -1, lastX = 127, lastY = 127, lastZ = 127;
    static int lastHdg = -999, lastBaseMv = -999, lastJoyMv = -999;

    uint8_t slot = (activeTarget == RC_TARGET_ROVERC) ? 0 : 1;
    const RobotLink& lk = robotLinks[slot];
    bool online = (lk.lastRxMs != 0) && (millis() - lk.lastRxMs < 1500);
    int hdg = (int)lroundf(lk.telem.heading_10x / 10.0f);
    int joyMv = (int)lroundf(joyBatV * 100.0f);
    uint8_t cap = speedCaps[speedCapIdx];

    if (!force &&
        activeTarget == lastTarget &&
        cap == lastCap &&
        (online ? 1 : 0) == lastOnline &&
        lk.telem.flags == lastFlags &&
        lk.telem.battery_pct == lastBat &&
        outX == lastX && outY == lastY && outZ == lastZ &&
        hdg == lastHdg &&
        lk.telem.base_mv == lastBaseMv &&
        joyMv == lastJoyMv) {
        return;
    }

    uint32_t t0 = micros();
    auto& d = M5.Display;
    d.startWrite();
    if (force) d.fillScreen(TFT_BLACK);

    bool hdrDirty = force || activeTarget != lastTarget || cap != lastCap ||
                    (online ? 1 : 0) != lastOnline || joyMv != lastJoyMv;
    bool telDirty = force || activeTarget != lastTarget || (online ? 1 : 0) != lastOnline ||
                    lk.telem.flags != lastFlags || lk.telem.battery_pct != lastBat ||
                    hdg != lastHdg || lk.telem.base_mv != lastBaseMv;
    bool vecDirty = force || outX != lastX || outY != lastY || outZ != lastZ;
    bool ftrDirty = force || activeTarget != lastTarget || (online ? 1 : 0) != lastOnline ||
                    ((lk.telem.flags ^ lastFlags) & RC_STAT_TRIPPED) != 0;

    if (hdrDirty) {
        uint16_t hdrBg = online ? (activeTarget == RC_TARGET_ROVERC ? 0x0265 : 0x2940) : 0x4000;
        d.fillRect(0, 0, 128, 22, hdrBg);
        d.setTextSize(1);
        d.setTextColor(TFT_WHITE, hdrBg);
        d.setCursor(4, 3);
        d.print(activeTarget == RC_TARGET_ROVERC ? "ROVERC-PRO" : "BUGC2     ");
        d.setCursor(82, 3);
        d.print(online ? "ONLINE " : "OFFLINE");
        d.setCursor(4, 13);
        if (joyBat1V > 2.0f && joyBat2V > 2.0f) {
            d.printf("C:%2u%% %.1f/%.1fV  ", cap, joyBat1V, joyBat2V);
        } else {
            d.printf("Cap:%2u%%  Joy:%.2fV ", cap, joyBatV);
        }
    }

    if (telDirty) {
        d.setTextSize(1);
        d.setTextColor(TFT_CYAN, TFT_BLACK);
        d.setCursor(4, 28);
        if (online) {
            d.printf("Bat:%3d%% %s %s  ",
                     lk.telem.battery_pct,
                     (lk.telem.flags & RC_STAT_CHARGING) ? "CHG" : "   ",
                     (lk.telem.flags & RC_STAT_CUSTOM_A3) ? "A3" : "  ");
            d.setCursor(4, 40);
            if (lk.telem.base_mv > 0) {
                d.printf("Base:%.2fV H:%3d ", lk.telem.base_mv / 1000.0f, hdg);
            } else {
                d.printf("Base:%s H:%3d ",
                         (lk.telem.flags & RC_STAT_BASE_OK) ? "OK  " : "WAIT", hdg);
            }
            d.setCursor(4, 52);
            d.setTextColor((lk.telem.flags & RC_STAT_HH_ON) ? TFT_GREEN : TFT_YELLOW, TFT_BLACK);
            d.printf("HH:%s  %s    ",
                     (lk.telem.flags & RC_STAT_HH_ON) ? "ON " : "OFF",
                     (activeTarget == RC_TARGET_ROVERC)
                         ? (lk.telem.servo0 < 45 ? "GRIP:OPEN " : "GRIP:CLOSE")
                         : "          ");
        } else {
            d.print("Waiting for robot... ");
            d.setCursor(4, 40);
            d.print("Tap screen to swap   ");
            d.setCursor(4, 52);
            d.print("                     ");
        }
    }

    if (vecDirty) {
        if (force) d.drawFastHLine(4, 66, 120, TFT_DARKGREY);
        d.setTextSize(1);
        d.setTextColor(TFT_YELLOW, TFT_BLACK);
        d.setCursor(4, 72);
        d.printf("X:%+4d Y:%+4d      ", outX, outY);
        d.setCursor(4, 84);
        d.printf("Z:%+4d             ", outZ);
    }

    if (ftrDirty) {
        d.setTextSize(1);
        if (online && (lk.telem.flags & RC_STAT_TRIPPED)) {
            d.fillRect(0, 98, 128, 30, TFT_RED);
            d.setTextColor(TFT_WHITE, TFT_RED);
            d.setCursor(10, 102);
            d.print("SAFETY STOP HIT!");
            d.setCursor(10, 114);
            d.print("Press R-Stk = RST");
        } else {
            d.fillRect(0, 98, 128, 30, TFT_BLACK);
            d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
            d.setCursor(4, 100);
            d.print("Scr:Swap  L:Cap      ");
            d.setCursor(4, 110);
            d.print(activeTarget == RC_TARGET_ROVERC ? "R:Grip LStk:HH RStk:STOP" : "R:LEDs LStk:HH RStk:STOP");
        }
    }
    d.endWrite();

    lastTarget = activeTarget;
    lastCap = cap;
    lastOnline = online ? 1 : 0;
    lastFlags = lk.telem.flags;
    lastBat = lk.telem.battery_pct;
    lastX = outX; lastY = outY; lastZ = outZ;
    lastHdg = hdg;
    lastBaseMv = lk.telem.base_mv;
    lastJoyMv = joyMv;

    uint32_t dt = micros() - t0;
    if (dt > maxDrawUs) maxDrawUs = dt;
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_imu = false;
    cfg.internal_rtc = false;
    cfg.internal_spk = false;
    M5.begin(cfg);
    M5.Display.setRotation(0);

    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);
    pinMode(JOY_BUZZ_PIN, OUTPUT);
    digitalWrite(JOY_BUZZ_PIN, LOW);

    Wire.begin(JOY_SDA_PIN, JOY_SCL_PIN, 400000U);
    Wire.setTimeOut(10);
    calibrateSticks();
    readRegU8(REG_JOY_FW, &joyFwVer);
    {
        uint16_t b1 = 0, b2 = 0;
        if (readRegU16(REG_BAT_1, &b1)) joyBat1V = b1 / 1000.0f;
        if (readRegU16(REG_BAT_2, &b2)) joyBat2V = b2 / 1000.0f;
        joyBatV = (joyBat2V > joyBat1V) ? joyBat2V : joyBat1V;
        Serial.printf("[JOY] STM32 fw=%u b1=%.2fV b2=%.2fV\n", joyFwVer, joyBat1V, joyBat2V);
    }

    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);
    WiFi.setSleep(false);
    esp_wifi_set_channel(RC_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_now_init() == ESP_OK) {
        esp_now_register_send_cb(onEspNowSent);
        esp_now_register_recv_cb(onTelemRecv);
        esp_now_peer_info_t peer = {};
        memcpy(peer.peer_addr, RC_BROADCAST_MAC, 6);
        peer.channel = 0;
        peer.ifidx = WIFI_IF_STA;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
        Serial.printf("[JOY] ESP-NOW started on ch=%u (PS=NONE)\n", RC_WIFI_CHANNEL);
    } else {
        Serial.println("[JOY] ESP-NOW init failed!");
    }

    drawUi(true);
    beep(1800, 40);
}

void loop() {
    uint32_t loopStartUs = micros();
    M5.update();
    uint32_t nowMs = millis();

    // Process incoming telemetry packet
    uint8_t gotSlot = 0xFF;
    RcTelemPacket pkt = {};
    uint8_t pktMac[6] = {};
    portENTER_CRITICAL(&telemMux);
    if (rxTelemSlot != 0xFF) {
        gotSlot = rxTelemSlot;
        memcpy(&pkt, &rxTelemBuf, sizeof(pkt));
        memcpy(pktMac, rxTelemMac, 6);
        rxTelemSlot = 0xFF;
    }
    portEXIT_CRITICAL(&telemMux);

    if (gotSlot < 2) {
        RobotLink& lk = robotLinks[gotSlot];
        bool firstSeen = (lk.lastRxMs == 0);
        if (pktMac[0] | pktMac[1] | pktMac[2] | pktMac[3] | pktMac[4] | pktMac[5]) {
            ensureRobotPeer(lk, pktMac);
        }
        bool trippedNow = (pkt.flags & RC_STAT_TRIPPED) != 0;
        if (trippedNow && !lk.prevTripped && pkt.robot_id == activeTarget) {
            beep(900, 120);
        }
        lk.prevTripped = trippedNow;
        memcpy(&lk.telem, &pkt, sizeof(pkt));
        lk.lastRxMs = nowMs;

        if (!autoPickedTarget && firstSeen) {
            uint8_t curSlot = (activeTarget == RC_TARGET_ROVERC) ? 0 : 1;
            if (robotLinks[curSlot].lastRxMs == 0) {
                activeTarget = pkt.robot_id;
                autoPickedTarget = true;
                Serial.printf("[JOY] Auto-selected %s\n",
                              activeTarget == RC_TARGET_ROVERC ? "RoverC-Pro" : "BugC2");
                drawUi(true);
            }
        }
    }

    // Screen button: short press swaps RoverC-Pro <-> BugC2; long press (>800 ms) recalibrates sticks
    static bool longCalDone = false;
    if (M5.BtnA.pressedFor(800) && !longCalDone) {
        longCalDone = true;
        calibrateSticks();
        beep(2400, 60);
    }
    if (M5.BtnA.wasReleased()) {
        if (!longCalDone) {
            activeTarget = (activeTarget == RC_TARGET_ROVERC) ? RC_TARGET_BUGC2 : RC_TARGET_ROVERC;
            autoPickedTarget = true;
            beep(activeTarget == RC_TARGET_ROVERC ? 1600 : 2100, 35);
            Serial.printf("[JOY] Target switched to %s\n",
                          activeTarget == RC_TARGET_ROVERC ? "RoverC-Pro" : "BugC2");
            drawUi(true);
        }
        longCalDone = false;
    }

    // Poll I2C JoyStick every 20 ms (50 Hz) & transmit ESP-NOW command
    if (nowMs - lastSendMs >= 20) {
        lastSendMs = nowMs;

        uint32_t i2cT0 = micros();
        uint16_t a, b, c, d;
        if (readRegU16(REG_LX, &a) && readRegU16(REG_LY, &b) &&
            readRegU16(REG_RX, &c) && readRegU16(REG_RY, &d)) {
            rawLX = a; rawLY = b; rawRX = c; rawRY = d;
            joyI2cOk = true;
        }
        if (nowMs - lastBatMs >= 500) {
            lastBatMs = nowMs;
            uint16_t b1 = 0, b2 = 0;
            if (readRegU16(REG_BAT_1, &b1)) joyBat1V = b1 / 1000.0f;
            if (readRegU16(REG_BAT_2, &b2)) joyBat2V = b2 / 1000.0f;
            joyBatV = (joyBat2V > joyBat1V) ? joyBat2V : joyBat1V;
        }
        for (uint8_t i = 0; i < 4; i++) {
            uint8_t bv = 1;
            if (readRegU8(REG_BTN_BASE + i, &bv)) {
                btnRaw[i] = ((~bv) & 0x01U) != 0U;
            }
        }
        uint32_t i2cDt = micros() - i2cT0;
        if (i2cDt > maxI2cUs) maxI2cUs = i2cDt;

        // Handle button edges (Left stick click: short = HH toggle, long >= 800 ms = Robot IMU zero)
        static uint32_t lStkPressMs = 0;
        static bool lStkLongDone = false;

        if (btnRaw[0] && !btnPrev[0]) {
            speedCapIdx = (speedCapIdx + 1) % 3;
            beep(1500 + speedCapIdx * 300, 25);
        }
        if (btnRaw[1] && !btnPrev[1]) {
            queueAction(RC_FLAG_AUX_TOGGLE);
            beep(2000, 25);
        }
        if (btnRaw[2] && !btnPrev[2]) {
            lStkPressMs = nowMs;
            lStkLongDone = false;
        } else if (btnRaw[2] && !lStkLongDone && (nowMs - lStkPressMs >= 800U)) {
            lStkLongDone = true;
            queueAction(RC_FLAG_CAL_IMU);
            beep(2400, 70);
        } else if (!btnRaw[2] && btnPrev[2] && !lStkLongDone) {
            queueAction(RC_FLAG_HH_TOGGLE);
            beep(1800, 25);
        }
        if (btnRaw[3] && !btnPrev[3]) {
            queueAction(RC_FLAG_ESTOP);
            beep(1000, 80);
        }
        for (uint8_t i = 0; i < 4; i++) btnPrev[i] = btnRaw[i];

        static const uint8_t bugcZCaps[3]   = {14, 22, 32};
        static const uint8_t rovercZCaps[3] = {18, 42, 75};
        uint8_t cap  = speedCaps[speedCapIdx];
        uint8_t zCap = (activeTarget == RC_TARGET_BUGC2) ? bugcZCaps[speedCapIdx] : rovercZCaps[speedCapIdx];
        outX = mapAxis(rawLX, centerLX,  1, cap,  0.35f);
        outY = mapAxis(rawLY, centerLY, -1, cap,  0.35f);
        outZ = mapAxis(rawRX, centerRX,  1, zCap, 0.65f);

        RcCmdPacket cmd = {};
        cmd.magic = RC_MAGIC;
        cmd.type = RC_PKT_CMD;
        cmd.target_id = activeTarget;
        cmd.seq = ++cmdSeq;
        cmd.x = outX;
        cmd.y = outY;
        cmd.z = outZ;
        cmd.action_id = actionId;
        cmd.action_flags = (pendingRepeat > 0) ? pendingFlags : 0;
        if (pendingRepeat > 0) {
            pendingRepeat--;
            if (pendingRepeat == 0) pendingFlags = 0;
        }
        cmd.crc16 = rcCrc16((const uint8_t*)&cmd, sizeof(cmd) - sizeof(cmd.crc16));

        uint8_t slot = (activeTarget == RC_TARGET_ROVERC) ? 0 : 1;
        const RobotLink& lk = robotLinks[slot];
        const uint8_t* dst = (lk.hasMac && lk.peerAdded) ? lk.mac : RC_BROADCAST_MAC;
        esp_now_send(dst, (const uint8_t*)&cmd, sizeof(cmd));
    }

    // Serial helpers for diagnostics / automated testing
    while (Serial.available()) {
        int c = Serial.read();
        if (c == 's' || c == 'S') {
            activeTarget = (activeTarget == RC_TARGET_ROVERC) ? RC_TARGET_BUGC2 : RC_TARGET_ROVERC;
            autoPickedTarget = true;
            Serial.printf("[JOY] Switched target to %s\n",
                          activeTarget == RC_TARGET_ROVERC ? "RoverC-Pro" : "BugC2");
            drawUi(true);
        } else if (c == 'a' || c == 'A') {
            queueAction(RC_FLAG_AUX_TOGGLE);
        } else if (c == 'i' || c == 'I') {
            queueAction(RC_FLAG_CAL_IMU);
        } else if (c == 'e' || c == 'E') {
            queueAction(RC_FLAG_ESTOP);
        }
    }

    if (nowMs - lastDrawMs >= 100) {
        lastDrawMs = nowMs;
        drawUi(false);
    }

    if (nowMs - lastLogMs >= 2000) {
        lastLogMs = nowMs;
        if (Serial) {
            uint8_t slot = (activeTarget == RC_TARGET_ROVERC) ? 0 : 1;
            const RobotLink& lk = robotLinks[slot];
            bool online = (lk.lastRxMs != 0) && (nowMs - lk.lastRxMs < 1500);
            Serial.printf("[JOY] i2c=%s b1=%.2fV b2=%.2fV tgt=%s(%s,%s) tx=%u/%u loop=%luus i2c=%luus draw=%luus xyz=(%d,%d,%d) r_bat=%d%%\n",
                          joyI2cOk ? "OK" : "ERR",
                          joyBat1V, joyBat2V,
                          activeTarget == RC_TARGET_ROVERC ? "RoverC" : "BugC2",
                          online ? "ON" : "OFF",
                          (lk.hasMac && lk.peerAdded) ? "UNI" : "BC",
                          txOkCount, txFailCount,
                          (unsigned long)maxLoopUs, (unsigned long)maxI2cUs, (unsigned long)maxDrawUs,
                          outX, outY, outZ,
                          online ? lk.telem.battery_pct : -1);
        }
        txOkCount = 0;
        txFailCount = 0;
        maxLoopUs = 0;
        maxI2cUs = 0;
        maxDrawUs = 0;
    }

    uint32_t loopDt = micros() - loopStartUs;
    if (loopDt > maxLoopUs) maxLoopUs = loopDt;
}
