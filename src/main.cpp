#include <Arduino.h>
#include <M5Unified.h>
#include <M5_RoverC.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <math.h>
#include "web_ui.h"

// Wi-Fi Access Point configuration
static const char* AP_SSID = "RoverC-Pro";
static const char* AP_PASS = "rover1234";
static const byte DNS_PORT = 53;

// Timing & safety constants
static const uint32_t WATCHDOG_MS = 600;
static const uint32_t IMU_INTERVAL_MS = 10;      // 100 Hz IMU loop
static const uint32_t AUTO_TURN_TIMEOUT_MS = 3500;
static const float TILT_LIMIT_DEG = 42.0f;       // Tip-over threshold
static const float IMPACT_JERK_G = 1.85f;        // Collision delta-accel threshold

M5_RoverC roverc;
WebServer server(80);
DNSServer dnsServer;

// Drive & servo state (user-requested)
static int8_t curX = 0;
static int8_t curY = 0;
static int8_t curZ = 0;
static int8_t outZ = 0;  // Actual Z sent to motors (includes heading hold / auto-turn)
static uint8_t servoAngles[2] = {90, 90};
static uint32_t lastDriveMs = 0;
static uint32_t lastScreenMs = 0;
static bool gripperClosed = true;
static bool roverConnected = false;

// IMU state & calibration
static bool imuReady = false;
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
static float upX = 0.0f, upY = 1.0f, upZ = 0.0f;
static float prevAx = 0.0f, prevAy = 1.0f, prevAz = 0.0f;
static float headingDeg = 0.0f;   // 0..360, clockwise positive
static float yawRateCW = 0.0f;    // deg/s, clockwise positive
static float pitchDeg = 0.0f;
static float rollDeg = 0.0f;
static float tiltDeg = 0.0f;
static uint32_t lastImuUs = 0;
static uint32_t lastImuPollMs = 0;

// IMU-assisted features
static bool headingHoldEnabled = true;
static bool safetyEnabled = true;
static float targetHeadingDeg = 0.0f;
static bool autoTurnActive = false;
static float autoTurnTargetDeg = 0.0f;
static uint32_t autoTurnStartMs = 0;
static uint32_t autoTurnSettledMs = 0;
static bool safetyTripped = false;
static const char* safetyReason = "";

static int8_t clampSpeed(int v) {
    if (v > 100) return 100;
    if (v < -100) return -100;
    return static_cast<int8_t>(v);
}

static float wrap360(float deg) {
    while (deg >= 360.0f) deg -= 360.0f;
    while (deg < 0.0f) deg += 360.0f;
    return deg;
}

static float wrap180(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static void sendMotorsRaw(int8_t x, int8_t y, int8_t z) {
    outZ = z;
    // M5_RoverC treats positive Z as CCW (left); negate so +Z = spin right, -Z = spin left
    roverc.setSpeed(x, y, static_cast<int8_t>(-z));
}

static void emergencyStop(bool clearSafety = false) {
    curX = 0;
    curY = 0;
    curZ = 0;
    autoTurnActive = false;
    if (clearSafety) {
        safetyTripped = false;
        safetyReason = "";
    }
    sendMotorsRaw(0, 0, 0);
}

static void applyUserDrive(int8_t x, int8_t y, int8_t z) {
    if (x != 0 || y != 0 || z != 0) {
        autoTurnActive = false;
    }
    if (safetyTripped) {
        curX = 0; curY = 0; curZ = 0;
        sendMotorsRaw(0, 0, 0);
        return;
    }
    bool wasMovingStraight = (curX != 0 || curY != 0) && curZ == 0;
    bool nowMovingStraight = (x != 0 || y != 0) && z == 0;
    if (nowMovingStraight && !wasMovingStraight) {
        targetHeadingDeg = headingDeg;
    }
    curX = x;
    curY = y;
    curZ = z;
    lastDriveMs = millis();

    if (!nowMovingStraight || !headingHoldEnabled || !imuReady) {
        if (z != 0) targetHeadingDeg = headingDeg;
        sendMotorsRaw(curX, curY, curZ);
    }
}

static void calibrateImu() {
    if (!M5.Imu.isEnabled()) {
        imuReady = false;
        return;
    }
    emergencyStop(true);

    const int samples = 80;
    float sumGx = 0, sumGy = 0, sumGz = 0;
    float sumAx = 0, sumAy = 0, sumAz = 0;
    for (int i = 0; i < samples; i++) {
        float ax, ay, az, gx, gy, gz;
        M5.Imu.getAccel(&ax, &ay, &az);
        M5.Imu.getGyro(&gx, &gy, &gz);
        sumGx += gx; sumGy += gy; sumGz += gz;
        sumAx += ax; sumAy += ay; sumAz += az;
        delay(5);
    }
    gyroBiasX = sumGx / samples;
    gyroBiasY = sumGy / samples;
    gyroBiasZ = sumGz / samples;

    float avgAx = sumAx / samples;
    float avgAy = sumAy / samples;
    float avgAz = sumAz / samples;
    float mag = sqrtf(avgAx * avgAx + avgAy * avgAy + avgAz * avgAz);
    if (mag > 0.2f) {
        upX = avgAx / mag;
        upY = avgAy / mag;
        upZ = avgAz / mag;
    } else {
        upX = 0.0f; upY = 1.0f; upZ = 0.0f;
    }
    prevAx = avgAx;
    prevAy = avgAy;
    prevAz = avgAz;

    headingDeg = 0.0f;
    targetHeadingDeg = 0.0f;
    yawRateCW = 0.0f;
    tiltDeg = 0.0f;
    lastImuUs = micros();
    imuReady = true;
    Serial.printf("[IMU] Calibrated. Up=(%.2f,%.2f,%.2f) Bias=(%.2f,%.2f,%.2f)\n",
                  upX, upY, upZ, gyroBiasX, gyroBiasY, gyroBiasZ);
}

static void updateImuAndControl() {
    if (!imuReady) return;
    uint32_t nowMs = millis();
    if (nowMs - lastImuPollMs < IMU_INTERVAL_MS) return;
    lastImuPollMs = nowMs;

    uint32_t nowUs = micros();
    float dt = (nowUs - lastImuUs) * 1e-6f;
    lastImuUs = nowUs;
    if (dt <= 0.0f || dt > 0.2f) dt = 0.01f;

    float ax, ay, az, gx, gy, gz;
    M5.Imu.getAccel(&ax, &ay, &az);
    M5.Imu.getGyro(&gx, &gy, &gz);

    // Calibrated gyro projected onto calibrated "up" axis -> clockwise yaw rate (deg/s)
    float cgx = gx - gyroBiasX;
    float cgy = gy - gyroBiasY;
    float cgz = gz - gyroBiasZ;
    float rate = -(cgx * upX + cgy * upY + cgz * upZ);
    if (fabsf(rate) < 0.35f) rate = 0.0f;  // deadzone to suppress idle drift
    yawRateCW = rate;
    headingDeg = wrap360(headingDeg + yawRateCW * dt);

    // Tilt relative to calibrated upright vector
    float amag = sqrtf(ax * ax + ay * ay + az * az);
    if (amag > 0.1f) {
        float cosT = (ax * upX + ay * upY + az * upZ) / amag;
        if (cosT > 1.0f) cosT = 1.0f;
        if (cosT < -1.0f) cosT = -1.0f;
        tiltDeg = acosf(cosT) * 57.2957795f;
    }

    // Pitch & roll relative to the vertical axis (M5Unified normalizes Z as vertical when upright in RoverC)
    float vert = fabsf(az) > 0.15f ? fabsf(az) : 0.15f;
    pitchDeg = atan2f(ax, vert) * 57.2957795f;
    rollDeg  = atan2f(ay, vert) * 57.2957795f;

    // Impact jerk magnitude (change in acceleration vector)
    float jerk = sqrtf((ax - prevAx) * (ax - prevAx) +
                       (ay - prevAy) * (ay - prevAy) +
                       (az - prevAz) * (az - prevAz));
    prevAx = ax; prevAy = ay; prevAz = az;

    // Tilt / Collision Safety Stop
    bool isMoving = (curX != 0 || curY != 0 || curZ != 0 || autoTurnActive);
    if (safetyEnabled && !safetyTripped) {
        if (tiltDeg > TILT_LIMIT_DEG) {
            safetyTripped = true;
            safetyReason = "TILT";
            emergencyStop(false);
            Serial.printf("[SAFETY] Tilt stop triggered (%.1f deg)\n", tiltDeg);
            return;
        }
        if (isMoving && jerk > IMPACT_JERK_G) {
            safetyTripped = true;
            safetyReason = "IMPACT";
            emergencyStop(false);
            Serial.printf("[SAFETY] Impact stop triggered (jerk=%.2fg)\n", jerk);
            return;
        }
    }

    if (safetyTripped) return;

    // Turn-by-angle closed-loop controller with adaptive stiction boost
    if (autoTurnActive) {
        static uint32_t lastTurnLogMs = 0;
        static float stictionBoost = 0.0f;
        float err = wrap180(autoTurnTargetDeg - headingDeg);

        if (nowMs - autoTurnStartMs > AUTO_TURN_TIMEOUT_MS) {
            Serial.printf("[TURN] TIMEOUT hdg=%.1f tgt=%.1f err=%.1f rate=%.1f\n",
                          headingDeg, autoTurnTargetDeg, err, yawRateCW);
            autoTurnActive = false;
            stictionBoost = 0.0f;
            sendMotorsRaw(0, 0, 0);
            targetHeadingDeg = headingDeg;
            return;
        }

        // Stop as soon as we're inside the deadband
        if (fabsf(err) <= 3.5f) {
            sendMotorsRaw(0, 0, 0);
            stictionBoost = 0.0f;
            if (autoTurnSettledMs == 0) autoTurnSettledMs = nowMs;
            if (fabsf(yawRateCW) < 12.0f || (nowMs - autoTurnSettledMs > 180)) {
                Serial.printf("[TURN] DONE hdg=%.1f tgt=%.1f err=%.1f rate=%.1f dt=%lums\n",
                              headingDeg, autoTurnTargetDeg, err, yawRateCW,
                              (unsigned long)(nowMs - autoTurnStartMs));
                autoTurnActive = false;
                targetHeadingDeg = headingDeg;
            }
            return;
        }

        autoTurnSettledMs = 0;
        float cmd = err * 0.90f - yawRateCW * 0.10f;
        if (cmd > 42.0f) cmd = 42.0f;
        if (cmd < -42.0f) cmd = -42.0f;

        // Keep enough torque to glide through the last ~15 deg on desk,
        // and ramp up further if stalled on high-friction surfaces like carpet
        if (fabsf(yawRateCW) < 12.0f) {
            stictionBoost += 0.45f;
            if (stictionBoost > 22.0f) stictionBoost = 22.0f;
        } else if (fabsf(yawRateCW) > 45.0f) {
            stictionBoost *= 0.85f;
        }
        if (fabsf(yawRateCW) < 55.0f) {
            float minCmd = 17.0f + stictionBoost;
            if (minCmd > 39.0f) minCmd = 39.0f;
            if (fabsf(cmd) < minCmd) cmd = (err > 0 ? minCmd : -minCmd);
        }

        int8_t zOut = clampSpeed(static_cast<int>(roundf(cmd)));
        sendMotorsRaw(0, 0, zOut);

        if (nowMs - lastTurnLogMs >= 50) {
            lastTurnLogMs = nowMs;
            Serial.printf("[TURN] t=%4lums hdg=%6.1f tgt=%6.1f err=%+6.1f rate=%+6.1f cmd=%+4d\n",
                          (unsigned long)(nowMs - autoTurnStartMs),
                          headingDeg, autoTurnTargetDeg, err, yawRateCW, zOut);
        }
        return;
    }

    // Heading Hold while driving straight/strafing (curZ == 0)
    if (headingHoldEnabled && (curX != 0 || curY != 0) && curZ == 0) {
        float err = wrap180(targetHeadingDeg - headingDeg);
        float zCorr = 0.0f;
        if (fabsf(err) > 1.0f) {
            zCorr = err * 1.5f - yawRateCW * 0.08f;
            if (zCorr > 35.0f) zCorr = 35.0f;
            if (zCorr < -35.0f) zCorr = -35.0f;
        }
        sendMotorsRaw(curX, curY, clampSpeed(static_cast<int>(roundf(zCorr))));
    } else if (curX == 0 && curY == 0 && curZ == 0) {
        targetHeadingDeg = headingDeg;
    }
}

static const char* getChargeStateStr(m5::Power_Class::is_charging_t st, int32_t bat, int16_t vbusMv) {
    if (st == m5::Power_Class::is_charging) return "CHG";
    if (vbusMv > 4200 && bat >= 95) return "FULL";
    if (st == m5::Power_Class::is_discharging) return "DIS";
    return "UNK";
}

static void drawStaticScreen() {
    auto& disp = M5.Display;
    disp.startWrite();
    disp.fillScreen(TFT_BLACK);

    disp.setTextColor(TFT_CYAN, TFT_BLACK);
    disp.setTextSize(2);
    disp.setCursor(4, 4);
    disp.print("RoverC-Pro");

    disp.setTextSize(1);
    disp.drawFastHLine(4, 24, disp.width() - 8, TFT_DARKGREY);

    disp.setTextColor(TFT_WHITE, TFT_BLACK);
    disp.setCursor(4, 30);
    disp.printf("SSID: %s", AP_SSID);
    disp.setCursor(4, 42);
    disp.printf("PASS: %s", AP_PASS);
    disp.setCursor(4, 54);
    disp.printf("IP:   %s", WiFi.softAPIP().toString().c_str());

    disp.drawFastHLine(4, 80, disp.width() - 8, TFT_DARKGREY);

    disp.setTextColor(TFT_DARKGREY, TFT_BLACK);
    disp.setCursor(4, 206);
    disp.print("BtnA: E-STOP/Reset");
    disp.setCursor(4, 218);
    disp.print("BtnB: Gripper");
    disp.endWrite();
}

static void drawScreen(bool force = false) {
    static int lastClients = -1;
    static int32_t lastBat = -1;
    static int32_t lastCurMa = 99999;
    static int lastChgState = -1;
    static int8_t lastX = 127, lastY = 127, lastZ = 127;
    static uint8_t lastS0 = 255, lastS1 = 255;
    static bool lastBase = false;
    static int lastHdg = -999;
    static int lastTilt = -999;
    static bool lastTrip = false;

    int clients = WiFi.softAPgetStationNum();
    int32_t bat = M5.Power.getBatteryLevel();
    auto chg = M5.Power.isCharging();
    int32_t curMa = M5.Power.getBatteryCurrent();
    int16_t vbusMv = M5.Power.getVBUSVoltage();
    int32_t curDisplayMa = (curMa / 10) * 10;
    int chgCode = (chg == m5::Power_Class::is_charging) ? 1 : ((vbusMv > 4200 && bat >= 95) ? 2 : 0);
    int hdgInt = static_cast<int>(roundf(headingDeg)) % 360;
    int tiltInt = static_cast<int>(roundf(tiltDeg));

    if (!force &&
        clients == lastClients &&
        bat == lastBat &&
        curDisplayMa == lastCurMa &&
        chgCode == lastChgState &&
        curX == lastX && curY == lastY && outZ == lastZ &&
        servoAngles[0] == lastS0 && servoAngles[1] == lastS1 &&
        roverConnected == lastBase &&
        hdgInt == lastHdg &&
        tiltInt == lastTilt &&
        safetyTripped == lastTrip) {
        return;
    }

    lastClients = clients;
    lastBat = bat;
    lastCurMa = curDisplayMa;
    lastChgState = chgCode;
    lastX = curX; lastY = curY; lastZ = outZ;
    lastS0 = servoAngles[0]; lastS1 = servoAngles[1];
    lastBase = roverConnected;
    lastHdg = hdgInt;
    lastTilt = tiltInt;
    lastTrip = safetyTripped;

    const char* chgStr = getChargeStateStr(chg, bat, vbusMv);

    auto& disp = M5.Display;
    disp.startWrite();
    disp.setTextSize(1);

    disp.setTextColor(TFT_WHITE, TFT_BLACK);
    disp.setCursor(4, 66);
    disp.printf("Clients: %-3d", clients);

    uint16_t batColor = (chgCode == 1) ? TFT_CYAN : (bat > 20 ? TFT_GREEN : TFT_RED);
    disp.setTextColor(batColor, TFT_BLACK);
    disp.setCursor(4, 86);
    disp.printf("Bat:%3ld%% %-4s ", (long)bat, chgStr);
    disp.setCursor(4, 98);
    disp.printf("Cur:%+4ldmA    ", (long)curDisplayMa);

    disp.setTextColor(roverConnected ? TFT_GREEN : TFT_RED, TFT_BLACK);
    disp.setCursor(4, 112);
    disp.printf("Base: %-10s", roverConnected ? "OK (0x38)" : "NOT FOUND");

    disp.setTextColor(TFT_SKYBLUE, TFT_BLACK);
    disp.setCursor(4, 128);
    disp.printf("Hdg:%3d  Tlt:%2d", hdgInt, tiltInt);

    disp.setTextColor(TFT_YELLOW, TFT_BLACK);
    disp.setCursor(4, 144);
    disp.printf("X:%4d  Y:%4d", curX, curY);
    disp.setCursor(4, 156);
    disp.printf("Z:%4d  S0:%3u", outZ, servoAngles[0]);

    if (safetyTripped) {
        disp.setTextColor(TFT_WHITE, TFT_RED);
        disp.setCursor(4, 174);
        disp.printf(" STOP: %-11s", safetyReason);
    } else {
        disp.setTextColor(TFT_GREEN, TFT_BLACK);
        disp.setCursor(4, 174);
        disp.printf("HH:%s  SAFE:%s   ", headingHoldEnabled ? "ON " : "OFF", safetyEnabled ? "ON " : "OFF");
    }

    disp.endWrite();
}

static void handleRoot() {
    server.send_P(200, "text/html", WEB_UI_HTML);
}

static void handleDrive() {
    int x = server.hasArg("x") ? server.arg("x").toInt() : 0;
    int y = server.hasArg("y") ? server.arg("y").toInt() : 0;
    int z = server.hasArg("z") ? server.arg("z").toInt() : 0;
    applyUserDrive(clampSpeed(x), clampSpeed(y), clampSpeed(z));
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleStop() {
    emergencyStop(true);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleTurn() {
    if (!imuReady || safetyTripped) {
        server.send(409, "application/json", "{\"ok\":false}");
        return;
    }
    float deg = server.hasArg("deg") ? server.arg("deg").toFloat() : 0.0f;
    if (fabsf(deg) < 1.0f) {
        server.send(200, "application/json", "{\"ok\":true}");
        return;
    }
    curX = 0; curY = 0; curZ = 0;
    autoTurnTargetDeg = wrap360(headingDeg + deg);
    autoTurnStartMs = millis();
    autoTurnSettledMs = 0;
    autoTurnActive = true;
    Serial.printf("[TURN] START req=%+.1f hdg=%.1f tgt=%.1f\n", deg, headingDeg, autoTurnTargetDeg);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleCalibrate() {
    calibrateImu();
    drawScreen(true);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleConfig() {
    if (server.hasArg("hh")) {
        headingHoldEnabled = (server.arg("hh") == "1" || server.arg("hh") == "true");
        targetHeadingDeg = headingDeg;
    }
    if (server.hasArg("safe")) {
        safetyEnabled = (server.arg("safe") == "1" || server.arg("safe") == "true");
        if (!safetyEnabled) {
            safetyTripped = false;
            safetyReason = "";
        }
    }
    if (server.hasArg("reset_safety")) {
        safetyTripped = false;
        safetyReason = "";
    }
    drawScreen(true);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleServo() {
    int ch = server.hasArg("ch") ? server.arg("ch").toInt() : 0;
    int angle = server.hasArg("angle") ? server.arg("angle").toInt() : 90;
    if (ch < 0) ch = 0;
    if (ch > 1) ch = 1;
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    servoAngles[ch] = static_cast<uint8_t>(angle);
    roverc.setServoAngle(static_cast<uint8_t>(ch), servoAngles[ch]);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleStatus() {
    int32_t bat = M5.Power.getBatteryLevel();
    auto chg = M5.Power.isCharging();
    int32_t curMa = M5.Power.getBatteryCurrent();
    int16_t vbusMv = M5.Power.getVBUSVoltage();
    const char* chgStr = getChargeStateStr(chg, bat, vbusMv);
    char buf[320];
    snprintf(buf, sizeof(buf),
             "{\"battery\":%ld,\"charge\":\"%s\",\"current_ma\":%ld,"
             "\"x\":%d,\"y\":%d,\"z\":%d,\"s0\":%u,\"s1\":%u,\"clients\":%d,"
             "\"imu\":%s,\"heading\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"tilt\":%.1f,"
             "\"hh\":%s,\"safe\":%s,\"tripped\":%s,\"reason\":\"%s\",\"turning\":%s}",
             (long)bat, chgStr, (long)curMa,
             curX, curY, outZ, servoAngles[0], servoAngles[1], WiFi.softAPgetStationNum(),
             imuReady ? "true" : "false", headingDeg, pitchDeg, rollDeg, tiltDeg,
             headingHoldEnabled ? "true" : "false",
             safetyEnabled ? "true" : "false",
             safetyTripped ? "true" : "false",
             safetyReason,
             autoTurnActive ? "true" : "false");
    server.send(200, "application/json", buf);
}

static void handleNotFound() {
    server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
    server.send(302, "text/plain", "");
}

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    M5.Display.setRotation(0);

    Serial.begin(115200);
    Serial.println("\n[RoverC-Pro] Booting...");

    // RoverC-Pro HAT communicates over I2C on GPIO 0 (SDA) and GPIO 26 (SCL) at 0x38
    roverConnected = roverc.begin(&Wire, 0, 26, 0x38);
    Serial.printf("[RoverC-Pro] I2C Base (0x38): %s\n", roverConnected ? "OK" : "NOT FOUND (check rear switch)");
    if (roverConnected) {
        roverc.setSpeed(0, 0, 0);
        roverc.setServoAngle(0, servoAngles[0]);
        roverc.setServoAngle(1, servoAngles[1]);
    }

    // Calibrate built-in MPU6886 IMU (keep rover still for ~0.4s at boot)
    calibrateImu();

    // Start Wi-Fi Access Point
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    IPAddress apIP = WiFi.softAPIP();
    Serial.printf("[RoverC-Pro] AP Started: %s (%s)\n", AP_SSID, apIP.toString().c_str());

    dnsServer.start(DNS_PORT, "*", apIP);

    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/drive", HTTP_POST, handleDrive);
    server.on("/api/stop", HTTP_POST, handleStop);
    server.on("/api/turn", HTTP_POST, handleTurn);
    server.on("/api/calibrate", HTTP_POST, handleCalibrate);
    server.on("/api/config", HTTP_POST, handleConfig);
    server.on("/api/servo", HTTP_POST, handleServo);
    server.on("/api/status", HTTP_GET, handleStatus);
    server.onNotFound(handleNotFound);
    server.begin();

    drawStaticScreen();
    drawScreen(true);
}

void loop() {
    M5.update();
    dnsServer.processNextRequest();
    server.handleClient();

    // High-rate IMU integration, heading hold, auto-turn, and tilt/impact safety
    updateImuAndControl();

    // Physical button A: Emergency Stop (and clears safety trip)
    if (M5.BtnA.wasPressed()) {
        emergencyStop(true);
        drawScreen(true);
    }

    // Physical button B: Toggle Gripper Open/Close for quick local testing
    if (M5.BtnB.wasPressed()) {
        gripperClosed = !gripperClosed;
        servoAngles[0] = gripperClosed ? 90 : 10;
        roverc.setServoAngle(0, servoAngles[0]);
        drawScreen(true);
    }

    // Safety watchdog: stop manual drive if client stops sending heartbeats
    if (!autoTurnActive && (curX != 0 || curY != 0 || curZ != 0) && (millis() - lastDriveMs > WATCHDOG_MS)) {
        emergencyStop(false);
    }

    // Refresh LCD every 250 ms (only redraws changed values)
    if (millis() - lastScreenMs > 250) {
        lastScreenMs = millis();
        drawScreen(false);
    }
}
