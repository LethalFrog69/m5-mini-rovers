#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <math.h>
#include "robot_hal.h"
#include "web_ui.h"
#include "stm32_ota.h"
#include "rc_protocol.h"

#if defined(ROBOT_BUGC2)
  static constexpr uint8_t MY_RC_TARGET_ID = RC_TARGET_BUGC2;
#else
  static constexpr uint8_t MY_RC_TARGET_ID = RC_TARGET_ROVERC;
#endif

static const byte DNS_PORT = 53;

// Timing & safety constants
static const uint32_t WATCHDOG_MS = 600;
static const uint32_t IMU_INTERVAL_MS = 10;      // 100 Hz IMU loop
static const uint32_t AUTO_TURN_TIMEOUT_MS = 3500;
static const float TILT_LIMIT_DEG = 45.0f;       // Tip-over threshold

WebServer server(80);
DNSServer dnsServer;

// Drive, servo & LED state
static int8_t curX = 0;
static int8_t curY = 0;
static int8_t curZ = 0;
static int8_t outZ = 0;
static uint8_t servoAngles[2] = {90, 90};
static uint32_t ledColors[2] = {0x001828, 0x001828};
static uint8_t ledPresetIdx = 0;
static uint32_t lastDriveMs = 0;
static uint32_t lastScreenMs = 0;
static uint32_t lastPowerLogMs = 0;
static bool gripperClosed = true;
static bool baseConnected = false;
static bool customStm32 = false;
static uint8_t stm32Sig = 0;
static bool chargeBoostEnabled = false;
static uint8_t tuneBrake = 0;
static uint8_t tuneDeadband = 0;
static uint8_t tuneSlew = 100;
static uint8_t tuneVcomp = 0;
static uint8_t tuneVnom20x = 74;
static uint8_t tuneAdcFilt = 4;
static bool tuneInitialized = false;

// ESP-NOW remote controller (Atom JoyStick) state
static portMUX_TYPE rcMux = portMUX_INITIALIZER_UNLOCKED;
static RcCmdPacket rcRxCmd = {};
static volatile bool rcRxPending = false;
static uint32_t rcLastRxMs = 0;
static uint32_t rcLastTelemMs = 0;
static uint8_t rcLastActionId = 0;
static bool rcActionInit = false;
static bool rcConnected = false;
static bool rcDriving = false;
static uint8_t rcCtrlMac[6] = {};
static bool rcCtrlMacPending = false;
static bool rcCtrlPeerAdded = false;
static uint16_t rcLastSeq = 0;
static bool rcSeqInit = false;
static uint16_t rcRxCount = 0;
static uint16_t rcDropCount = 0;
static uint32_t rcMaxGapMs = 0;
static uint32_t rcLastLogMs = 0;
static uint32_t rcLastBcastMs = 0;
static uint32_t rcMaxLoopUs = 0;

// IMU state & calibration
static bool imuReady = false;
static float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
static float upX = 0.0f, upY = 0.0f, upZ = 1.0f;
static float emaHx = 0.0f, emaHy = 0.0f, emaHz = 0.0f;
static float hBufX[4] = {0}, hBufY[4] = {0}, hBufZ[4] = {0};
static uint8_t hBufIdx = 0;
static uint32_t lastCmdStepMs = 0;
static uint32_t postTurnUntilMs = 0;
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
static float hhIntegral = 0.0f;
static float hhMaxErrDeg = 0.0f;
static bool hhWasActive = false;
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
    if (stm32OtaBusy || stm32Sig == STM32_BOOT_FW_SIG) return;
    robotSetSpeed(x, y, z);
}

static int8_t computeManualYaw(int8_t z) {
    if (z == 0 || !imuReady || ROBOT_MANUAL_YAW_RATE_PER_Z <= 0.0f) return z;
    float tgtRate = static_cast<float>(z) * ROBOT_MANUAL_YAW_RATE_PER_Z;
    if (tgtRate > ROBOT_MANUAL_YAW_MAX_DPS)  tgtRate = ROBOT_MANUAL_YAW_MAX_DPS;
    if (tgtRate < -ROBOT_MANUAL_YAW_MAX_DPS) tgtRate = -ROBOT_MANUAL_YAW_MAX_DPS;

    float out = static_cast<float>(z);
    if (z > 0 && yawRateCW > tgtRate) {
        out -= (yawRateCW - tgtRate) * ROBOT_MANUAL_YAW_DAMP;
        if (out < 0.0f) out = 0.0f;
    } else if (z < 0 && yawRateCW < tgtRate) {
        out -= (yawRateCW - tgtRate) * ROBOT_MANUAL_YAW_DAMP;
        if (out > 0.0f) out = 0.0f;
    }
    return clampSpeed(static_cast<int>(roundf(out)));
}

static void emergencyStop(bool clearSafety = false) {
    curX = 0;
    curY = 0;
    curZ = 0;
    autoTurnActive = false;
    postTurnUntilMs = 0;
    hhIntegral = 0.0f;
    hhMaxErrDeg = 0.0f;
    hhWasActive = false;
    if (clearSafety) {
        safetyTripped = false;
        safetyReason = "";
    }
    sendMotorsRaw(0, 0, 0);
}

static bool startAutoTurn(float deg) {
    if (!imuReady || safetyTripped || fabsf(deg) < 1.0f) return false;
    rcDriving = false;
    curX = 0; curY = 0; curZ = 0;
    postTurnUntilMs = 0;
    hhIntegral = 0.0f;
    hhMaxErrDeg = 0.0f;
    hhWasActive = false;
    autoTurnTargetDeg = wrap360(headingDeg + deg);
    autoTurnStartMs = millis();
    autoTurnSettledMs = 0;
    autoTurnActive = true;
    rcLastTelemMs = 0; // Send immediate telemetry with RC_STAT_TURNING
    Serial.printf("[TURN] START req=%+.1f hdg=%.1f tgt=%.1f\n", deg, headingDeg, autoTurnTargetDeg);
    return true;
}

static void applyUserDrive(int8_t x, int8_t y, int8_t z) {
    if (x != 0 || y != 0 || z != 0) {
        autoTurnActive = false;
    }
    if (safetyTripped) {
        curX = 0; curY = 0; curZ = 0;
        postTurnUntilMs = 0;
        hhIntegral = 0.0f;
        hhMaxErrDeg = 0.0f;
        hhWasActive = false;
        sendMotorsRaw(0, 0, 0);
        return;
    }
    int stepMag = abs((int)x - (int)curX) + abs((int)y - (int)curY) + abs((int)z - (int)curZ);
    if (stepMag >= 25) {
        lastCmdStepMs = millis();
    }
    if (curZ != 0 && z == 0 && (x != 0 || y != 0)) {
        postTurnUntilMs = millis() + 250;
    } else if (z != 0) {
        postTurnUntilMs = 0;
    }
    bool wasMovingStraight = (curX != 0 || curY != 0) && curZ == 0;
    bool nowMovingStraight = (x != 0 || y != 0) && z == 0;
    if (x == 0 && y == 0 && z == 0 && hhWasActive) {
        Serial.printf("[HH] DONE tgt=%.1f hdg=%.1f err=%+.1f maxErr=%.1f iTerm=%+.1f\n",
                      targetHeadingDeg, headingDeg, wrap180(targetHeadingDeg - headingDeg),
                      hhMaxErrDeg, hhIntegral);
        hhWasActive = false;
        hhIntegral = 0.0f;
        hhMaxErrDeg = 0.0f;
    }
    if (nowMovingStraight) {
        bool axisChanged = (x == 0) != (curX == 0) || (y == 0) != (curY == 0) ||
                           ((int)x * (int)curX < 0) || ((int)y * (int)curY < 0);
        if (!wasMovingStraight) {
            targetHeadingDeg = headingDeg;
            hhIntegral = 0.0f;
            hhMaxErrDeg = 0.0f;
        } else if (axisChanged) {
            hhIntegral = 0.0f;
        }
    }
    curX = x;
    curY = y;
    curZ = z;
    lastDriveMs = millis();

    if (!nowMovingStraight || !headingHoldEnabled || !imuReady) {
        if (z != 0) targetHeadingDeg = headingDeg;
        sendMotorsRaw(curX, curY, computeManualYaw(curZ));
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
        upX = 0.0f; upY = 0.0f; upZ = 1.0f;
    }
    emaHx = 0.0f;
    emaHy = 0.0f;
    emaHz = 0.0f;
    for (int i = 0; i < 4; i++) { hBufX[i] = 0.0f; hBufY[i] = 0.0f; hBufZ[i] = 0.0f; }
    hBufIdx = 0;
    postTurnUntilMs = 0;

    headingDeg = 0.0f;
    targetHeadingDeg = 0.0f;
    hhIntegral = 0.0f;
    hhMaxErrDeg = 0.0f;
    hhWasActive = false;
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
    if (fabsf(rate) < 0.35f) rate = 0.0f;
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

    // Pitch & roll relative to the vertical Z axis
    float vert = fabsf(az) > 0.15f ? fabsf(az) : 0.15f;
    pitchDeg = atan2f(ax, vert) * 57.2957795f;
    rollDeg  = atan2f(ay, vert) * 57.2957795f;

    // Horizontal impact impulse: 4-sample (40 ms) sliding vector average notches out
    // oscillatory mecanum roller chatter while preserving true unidirectional crashes.
    float aVert = ax * upX + ay * upY + az * upZ;
    float hx = ax - aVert * upX;
    float hy = ay - aVert * upY;
    float hz = az - aVert * upZ;
    hBufX[hBufIdx] = hx;
    hBufY[hBufIdx] = hy;
    hBufZ[hBufIdx] = hz;
    hBufIdx = (hBufIdx + 1) & 3;
    float avgHx = 0.25f * (hBufX[0] + hBufX[1] + hBufX[2] + hBufX[3]);
    float avgHy = 0.25f * (hBufY[0] + hBufY[1] + hBufY[2] + hBufY[3]);
    float avgHz = 0.25f * (hBufZ[0] + hBufZ[1] + hBufZ[2] + hBufZ[3]);

    float ihx = avgHx - emaHx;
    float ihy = avgHy - emaHy;
    float ihz = avgHz - emaHz;
    float horizImpulse = sqrtf(ihx * ihx + ihy * ihy + ihz * ihz);
    float rawImp = sqrtf((hx - emaHx) * (hx - emaHx) +
                         (hy - emaHy) * (hy - emaHy) +
                         (hz - emaHz) * (hz - emaHz));

    // Tilt / Collision Safety Stop
    static uint32_t tiltStartMs = 0;
    bool isTranslating = (curX != 0 || curY != 0);
    bool cmdSettled = (nowMs - lastCmdStepMs) > 160;

    if (safetyEnabled && !safetyTripped) {
        // Real tip-over has sustained tilt > TILT_LIMIT_DEG with |accel| near 1g
        // (ignores brief centripetal acceleration spikes during fast spins)
        bool realTilt = (tiltDeg > TILT_LIMIT_DEG) && (amag > 0.75f && amag < 1.25f);
        if (realTilt) {
            if (tiltStartMs == 0) tiltStartMs = nowMs;
            if (nowMs - tiltStartMs >= 250) {
                tiltStartMs = 0;
                safetyTripped = true;
                safetyReason = "TILT";
                emergencyStop(false);
                Serial.printf("[SAFETY] Tilt stop triggered (%.1f deg)\n", tiltDeg);
                return;
            }
        } else {
            tiltStartMs = 0;
        }
        if (isTranslating && !autoTurnActive && cmdSettled && horizImpulse > ROBOT_IMPACT_G) {
            safetyTripped = true;
            safetyReason = "IMPACT";
            emergencyStop(false);
            Serial.printf("[SAFETY] Impact stop triggered (imp=%.2fg raw=%.2fg)\n", horizImpulse, rawImp);
            return;
        }
    } else {
        tiltStartMs = 0;
    }
    emaHx += 0.08f * ihx; emaHy += 0.08f * ihy; emaHz += 0.08f * ihz;

    if (safetyTripped) return;

    // Turn-by-angle closed-loop controller with adaptive stiction boost
    if (autoTurnActive) {
        static uint32_t lastTurnLogMs = 0;
        static float stictionBoost = 0.0f;
        float err = wrap180(autoTurnTargetDeg - headingDeg);
        if (fabsf(err) > 179.0f) err = 180.0f;

        if (nowMs - autoTurnStartMs > AUTO_TURN_TIMEOUT_MS) {
            Serial.printf("[TURN] TIMEOUT hdg=%.1f tgt=%.1f err=%.1f rate=%.1f\n",
                          headingDeg, autoTurnTargetDeg, err, yawRateCW);
            autoTurnActive = false;
            stictionBoost = 0.0f;
            sendMotorsRaw(0, 0, 0);
            targetHeadingDeg = headingDeg;
            rcLastTelemMs = 0;
            return;
        }

        if (fabsf(err) <= ROBOT_TURN_TOL_DEG) {
            sendMotorsRaw(0, 0, 0);
            stictionBoost = 0.0f;
            if (autoTurnSettledMs == 0) autoTurnSettledMs = nowMs;
            if (fabsf(yawRateCW) < 12.0f || (nowMs - autoTurnSettledMs > 180)) {
                Serial.printf("[TURN] DONE hdg=%.1f tgt=%.1f err=%.1f rate=%.1f dt=%lums\n",
                              headingDeg, autoTurnTargetDeg, err, yawRateCW,
                              (unsigned long)(nowMs - autoTurnStartMs));
                autoTurnActive = false;
                targetHeadingDeg = headingDeg;
                rcLastTelemMs = 0;
            }
            return;
        }

        autoTurnSettledMs = 0;
        float cmd = err * 0.90f - yawRateCW * ROBOT_TURN_KD;
        if (cmd > ROBOT_TURN_MAX_CMD) cmd = ROBOT_TURN_MAX_CMD;
        if (cmd < -ROBOT_TURN_MAX_CMD) cmd = -ROBOT_TURN_MAX_CMD;

        if (fabsf(yawRateCW) < 12.0f) {
            stictionBoost += 0.45f;
            if (stictionBoost > 22.0f) stictionBoost = 22.0f;
        } else if (fabsf(yawRateCW) > 45.0f) {
            stictionBoost *= 0.85f;
        }
        if (fabsf(yawRateCW) < 55.0f) {
            float minCmd = ROBOT_TURN_MIN_CMD + stictionBoost;
            if (minCmd > ROBOT_TURN_MAX_CMD) minCmd = ROBOT_TURN_MAX_CMD;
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
        if (postTurnUntilMs != 0) {
            targetHeadingDeg = headingDeg;
            hhIntegral = 0.0f;
            hhMaxErrDeg = 0.0f;
            if (nowMs >= postTurnUntilMs || fabsf(yawRateCW) < 25.0f) {
                postTurnUntilMs = 0;
            }
            sendMotorsRaw(curX, curY, 0);
        } else {
            hhWasActive = true;
            float err = wrap180(targetHeadingDeg - headingDeg);
            if (fabsf(err) > hhMaxErrDeg) hhMaxErrDeg = fabsf(err);
            if (fabsf(err) > 0.4f) {
                hhIntegral += err * dt * ROBOT_HH_KI;
                if (hhIntegral > ROBOT_HH_MAX_I) hhIntegral = ROBOT_HH_MAX_I;
                if (hhIntegral < -ROBOT_HH_MAX_I) hhIntegral = -ROBOT_HH_MAX_I;
            }
            float pTerm = (fabsf(err) > 0.4f) ? (err * ROBOT_HH_KP) : 0.0f;
            float zCorr = pTerm + hhIntegral - yawRateCW * ROBOT_HH_KD;
            if (zCorr > ROBOT_HH_MAX_Z) zCorr = ROBOT_HH_MAX_Z;
            if (zCorr < -ROBOT_HH_MAX_Z) zCorr = -ROBOT_HH_MAX_Z;
            sendMotorsRaw(curX, curY, clampSpeed(static_cast<int>(roundf(zCorr))));
        }
    } else if (curZ != 0) {
        hhIntegral = 0.0f;
        targetHeadingDeg = headingDeg;
        sendMotorsRaw(curX, curY, computeManualYaw(curZ));
    } else {
        hhIntegral = 0.0f;
        postTurnUntilMs = 0;
        targetHeadingDeg = headingDeg;
    }
}

static const char* getChargeStateStr(m5::Power_Class::is_charging_t st, int32_t bat, int16_t vbusMv) {
    if (st == m5::Power_Class::is_charging) return "CHG";
    if (vbusMv > 4200 && bat >= 95) return "FULL";
    if (st == m5::Power_Class::is_discharging) return "DIS";
    return "";
}

static void syncCustomStm32() {
    if (!baseConnected) {
        stm32Sig = 0;
        customStm32 = false;
        return;
    }
    stm32Sig = robotReadFwSig();
    customStm32 = (stm32Sig == STM32_CUSTOM_FW_SIG);
    if (stm32Sig == STM32_BOOT_FW_SIG) {
        uint8_t info[8] = {0};
        if (stm32ReadBytes(0x00, info, 8)) {
            Serial.printf("[%s] STM32 FW: Bootloader v%u (0xB0, board=%c, %uKB, page>=%u)\n",
                          ROBOT_NAME, info[1], info[2], info[3], info[4]);
        } else {
            Serial.printf("[%s] STM32 FW: Bootloader (0xB0)\n", ROBOT_NAME);
        }
    } else if (customStm32) {
        if (!tuneInitialized) {
            robotReadReg8(STM32_REG_BRAKE, &tuneBrake);
            robotReadReg8(STM32_REG_DEADBAND, &tuneDeadband);
            robotReadReg8(STM32_REG_SLEW, &tuneSlew);
            robotReadReg8(STM32_REG_VCOMP, &tuneVcomp);
            robotReadReg8(STM32_REG_VNOM, &tuneVnom20x);
            robotReadReg8(STM32_REG_ADC_FILT, &tuneAdcFilt);
            if (ROBOT_DEFAULT_BRAKE != 0 && tuneBrake == 0) {
                tuneBrake = ROBOT_DEFAULT_BRAKE;
                robotWriteReg8(STM32_REG_BRAKE, tuneBrake);
            }
            if (ROBOT_DEFAULT_SLEW < 100 && tuneSlew == 100) {
                tuneSlew = ROBOT_DEFAULT_SLEW;
                robotWriteReg8(STM32_REG_SLEW, tuneSlew);
            }
            tuneInitialized = true;
        } else {
            robotWriteReg8(STM32_REG_BRAKE, tuneBrake);
            robotWriteReg8(STM32_REG_DEADBAND, tuneDeadband);
            robotWriteReg8(STM32_REG_SLEW, tuneSlew);
            robotWriteReg8(STM32_REG_VCOMP, tuneVcomp);
            robotWriteReg8(STM32_REG_VNOM, tuneVnom20x);
            robotWriteReg8(STM32_REG_ADC_FILT, tuneAdcFilt);
        }
        Serial.printf("[%s] STM32 FW: Custom 0xA3 (brake=%u db=%u slew=%u vcomp=%u vnom=%.2fV filt=%u)\n",
                      ROBOT_NAME, tuneBrake, tuneDeadband, tuneSlew, tuneVcomp, tuneVnom20x / 20.0f, tuneAdcFilt);
    } else {
        Serial.printf("[%s] STM32 FW: Stock (0x%02X)\n", ROBOT_NAME, stm32Sig);
    }
}

static bool hasChargeBoost() {
    return M5.Power.getType() == m5::Power_Class::pmic_axp192;
}

static void setChargeBoost(bool enable, const char* reason = nullptr) {
    if (!hasChargeBoost()) {
        chargeBoostEnabled = false;
        return;
    }
    if (enable) {
        if (!baseConnected || M5.Power.getVBUSVoltage() < 4200) {
            enable = false;
            reason = !baseConnected ? "no base" : "no USB";
        }
    }
    chargeBoostEnabled = enable;
    M5.Power.setChargeCurrent(enable ? 280 : 100);
    if (reason) {
        Serial.printf("[PWR] Charge current set to %umA (%s)\n", enable ? 280U : 100U, reason);
    } else {
        Serial.printf("[PWR] Charge current set to %umA\n", enable ? 280U : 100U);
    }
}

static void drawScreen(bool force = false);

static void enforceChargeBoostSafety() {
    if (chargeBoostEnabled && (!baseConnected || M5.Power.getVBUSVoltage() < 4200)) {
        setChargeBoost(false, !baseConnected ? "base disconnected" : "USB unplugged");
        drawScreen(true);
    }
}

static void updateBaseStatus(bool force = false) {
    if (!force && (stm32OtaBusy || curX != 0 || curY != 0 || curZ != 0 || autoTurnActive)) {
        return;
    }
    bool alive = false;
    for (int attempt = 0; attempt < 3; attempt++) {
        Wire.beginTransmission(0x38);
        if (Wire.endTransmission() == 0) {
            alive = true;
            break;
        }
        if (attempt < 2) delay(2);
    }
    bool changed = (alive != baseConnected);
    if (changed) {
        baseConnected = alive;
        Serial.printf("[%s] I2C Base (0x38): %s\n", ROBOT_NAME, baseConnected ? "CONNECTED" : "DISCONNECTED");
    }
    enforceChargeBoostSafety();
    if (force || changed || (alive && stm32Sig == STM32_BOOT_FW_SIG)) {
        syncCustomStm32();
    }
}

static void logPowerTelemetry() {
    int32_t bat = M5.Power.getBatteryLevel();
    int16_t batMv = M5.Power.getBatteryVoltage();
    auto chg = M5.Power.isCharging();
    int32_t curMa = M5.Power.getBatteryCurrent();
    int16_t vbusMv = M5.Power.getVBUSVoltage();
    const char* chgStr = getChargeStateStr(chg, bat, vbusMv);
    if (!chgStr[0]) chgStr = "UNK";

    if (M5.Power.getType() == m5::Power_Class::pmic_axp192) {
        auto& axp = M5.Power.Axp192;
        Serial.printf("[PWR] bat=%3ld%% (%.3fV) cur=%+4ldmA (chg=%.1f dis=%.1f) %s%s | VBUS=%.2fV %.0fmA | ACIN=%.2fV %.0fmA | APS=%.2fV EXT=%d\n",
                      (long)bat,
                      axp.getBatteryVoltage(),
                      (long)curMa,
                      axp.getBatteryChargeCurrent(),
                      axp.getBatteryDischargeCurrent(),
                      chgStr,
                      chargeBoostEnabled ? " BOOST" : "",
                      axp.getVBUSVoltage(),
                      axp.getVBUSCurrent(),
                      axp.getACINVoltage(),
                      axp.getACINCurrent(),
                      axp.getAPSVoltage(),
                      axp.getEXTEN() ? 1 : 0);
    } else {
        float baseV = (ROBOT_HAS_BASE_BATT && baseConnected) ? robotGetBaseVoltage() : -1.0f;
        Serial.printf("[PWR] bat=%3ld%% (%.3fV) %s | 16340=%.2fV\n",
                      (long)bat,
                      batMv / 1000.0f,
                      chgStr,
                      baseV);
    }
}

static void drawStaticScreen() {
    auto& disp = M5.Display;
    disp.startWrite();
    disp.fillScreen(TFT_BLACK);

    disp.setTextColor(TFT_CYAN, TFT_BLACK);
    disp.setTextSize(2);
    disp.setCursor(4, 4);
    disp.print(ROBOT_NAME);

    disp.setTextSize(1);
    disp.drawFastHLine(4, 24, disp.width() - 8, TFT_DARKGREY);

    disp.setTextColor(TFT_WHITE, TFT_BLACK);
    disp.setCursor(4, 30);
    disp.printf("SSID: %s", ROBOT_AP_SSID);
    disp.setCursor(4, 42);
    disp.printf("PASS: %s", ROBOT_AP_PASS);
    disp.setCursor(4, 54);
    disp.printf("IP:   %s", WiFi.softAPIP().toString().c_str());

    disp.drawFastHLine(4, 80, disp.width() - 8, TFT_DARKGREY);

    disp.setTextColor(TFT_DARKGREY, TFT_BLACK);
    disp.setCursor(4, 206);
    disp.print("BtnA: E-STOP/Reset");
    disp.setCursor(4, 218);
    disp.print(ROBOT_HAS_SERVOS ? "BtnB: Gripper" : "BtnB: LEDs");
    disp.endWrite();
}

static void drawScreen(bool force) {
    static int lastClients = -1;
    static int32_t lastBat = -1;
    static int32_t lastCurMa = 99999;
    static int lastBaseMv = -1;
    static int lastChgState = -1;
    static int8_t lastX = 127, lastY = 127, lastZ = 127;
    static uint8_t lastS0 = 255;
    static bool lastBase = false;
    static uint8_t lastSig = 255;
    static int lastHdg = -999;
    static int lastTilt = -999;
    static bool lastTrip = false;
    static bool lastBoost = false;

    int clients = WiFi.softAPgetStationNum();
    int32_t bat = M5.Power.getBatteryLevel();
    auto chg = M5.Power.isCharging();
    int32_t curMa = M5.Power.getBatteryCurrent();
    int16_t vbusMv = M5.Power.getVBUSVoltage();
    int32_t curDisplayMa = (curMa / 10) * 10;
    int chgCode = (chg == m5::Power_Class::is_charging) ? 1 : ((vbusMv > 4200 && bat >= 95) ? 2 : 0);
    float baseV = (ROBOT_HAS_BASE_BATT && baseConnected) ? robotGetBaseVoltage() : -1.0f;
    int baseMv = (baseV > 0.0f) ? static_cast<int>(roundf(baseV * 100.0f)) : -1;  // 0.01V steps
    int hdgInt = static_cast<int>(roundf(headingDeg)) % 360;
    int tiltInt = static_cast<int>(roundf(tiltDeg));

    if (!force &&
        clients == lastClients &&
        bat == lastBat &&
        curDisplayMa == lastCurMa &&
        baseMv == lastBaseMv &&
        chgCode == lastChgState &&
        curX == lastX && curY == lastY && outZ == lastZ &&
        servoAngles[0] == lastS0 &&
        baseConnected == lastBase &&
        stm32Sig == lastSig &&
        hdgInt == lastHdg &&
        tiltInt == lastTilt &&
        safetyTripped == lastTrip &&
        chargeBoostEnabled == lastBoost) {
        return;
    }

    lastClients = clients;
    lastBat = bat;
    lastCurMa = curDisplayMa;
    lastBaseMv = baseMv;
    lastChgState = chgCode;
    lastX = curX; lastY = curY; lastZ = outZ;
    lastS0 = servoAngles[0];
    lastBase = baseConnected;
    lastSig = stm32Sig;
    lastHdg = hdgInt;
    lastTilt = tiltInt;
    lastTrip = safetyTripped;
    lastBoost = chargeBoostEnabled;

    const char* chgStr = (chgCode == 1 && chargeBoostEnabled) ? "CHG+" : getChargeStateStr(chg, bat, vbusMv);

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
    if (ROBOT_HAS_BASE_BATT && baseV > 0.0f) {
        disp.printf("16340: %.2fV  ", baseV);
    } else {
        disp.printf("Cur:%+4ldmA    ", (long)curDisplayMa);
    }

    uint16_t baseColor = !baseConnected ? TFT_RED
                         : (stm32Sig == STM32_BOOT_FW_SIG ? TFT_YELLOW : TFT_GREEN);
    const char* baseTxt = !baseConnected ? "NOT FOUND"
                          : (stm32Sig == STM32_BOOT_FW_SIG ? "BOOT (0xB0)"
                             : (customStm32 ? "OK (0xA3)" : "OK (0x38)"));
    disp.setTextColor(baseColor, TFT_BLACK);
    disp.setCursor(4, 112);
    disp.printf("Base: %-11s", baseTxt);

    disp.setTextColor(TFT_SKYBLUE, TFT_BLACK);
    disp.setCursor(4, 128);
    disp.printf("Hdg:%3d  Tlt:%2d", hdgInt, tiltInt);

    disp.setTextColor(TFT_YELLOW, TFT_BLACK);
    disp.setCursor(4, 144);
    disp.printf("X:%4d  Y:%4d", curX, curY);
    disp.setCursor(4, 156);
    if (ROBOT_HAS_SERVOS) {
        disp.printf("Z:%4d  S0:%3u", outZ, servoAngles[0]);
    } else {
        disp.printf("Z:%4d        ", outZ);
    }

    if (safetyTripped) {
        disp.setTextColor(TFT_WHITE, TFT_RED);
        disp.setCursor(4, 174);
        disp.printf(" STOP: %-11s", safetyReason);
    } else if (stm32OtaBusy) {
        disp.setTextColor(TFT_BLACK, TFT_YELLOW);
        disp.setCursor(4, 174);
        disp.printf(" STM32 OTA %3d%%  ", (int)stm32OtaPct);
    } else {
        disp.setTextColor(TFT_GREEN, TFT_BLACK);
        disp.setCursor(4, 174);
        disp.printf("HH:%s  SAFE:%s   ", headingHoldEnabled ? "ON " : "OFF", safetyEnabled ? "ON " : "OFF");
    }

    disp.endWrite();
}

static void onOtaProgress(int pct, const char* msg) {
    (void)msg;
    auto& disp = M5.Display;
    disp.startWrite();
    disp.setTextSize(1);
    disp.setTextColor(TFT_BLACK, TFT_YELLOW);
    disp.setCursor(4, 174);
    disp.printf(" STM32 OTA %3d%%  ", pct);
    disp.endWrite();
}

static void sendJsonMsg(int code, bool ok, const String& msg) {
    String clean = msg;
    clean.replace("\"", "'");
    String json = String("{\"ok\":") + (ok ? "true" : "false") + ",\"msg\":\"" + clean + "\"}";
    server.send(code, "application/json", json);
}

static bool runBundledStm32Ota(String& err) {
    emergencyStop(true);
    bool ok = stm32FlashImage(BUNDLED_STM32_FW, BUNDLED_STM32_FW_LEN, onOtaProgress, err);
    updateBaseStatus(true);
    drawScreen(true);
    return ok;
}

static uint8_t* otaUploadBuf = nullptr;
static size_t   otaUploadLen = 0;
static bool     otaUploadErr = false;
static String   otaUploadErrMsg;

static void handleStm32FlashBundled() {
    String err;
    bool ok = runBundledStm32Ota(err);
    sendJsonMsg(ok ? 200 : 500, ok, ok ? String(stm32OtaMsg) : err);
}

static void handleStm32FlashUpload() {
    HTTPUpload& up = server.upload();
    if (up.status == UPLOAD_FILE_START) {
        if (otaUploadBuf) { free(otaUploadBuf); otaUploadBuf = nullptr; }
        otaUploadLen = 0;
        otaUploadErr = false;
        otaUploadErrMsg = "";
        if (stm32OtaBusy) {
            otaUploadErr = true;
            otaUploadErrMsg = "OTA already in progress";
            return;
        }
        if (up.totalSize > 65536U) {
            otaUploadErr = true;
            otaUploadErrMsg = "File exceeds 64 KB limit";
            return;
        }
        otaUploadBuf = (uint8_t*)malloc(65536U);
        if (!otaUploadBuf) {
            otaUploadErr = true;
            otaUploadErrMsg = "Out of ESP32 heap memory";
        }
    } else if (up.status == UPLOAD_FILE_WRITE) {
        if (!otaUploadErr && otaUploadBuf) {
            if (otaUploadLen + up.currentSize > 65536U) {
                otaUploadErr = true;
                otaUploadErrMsg = "File exceeds 64 KB limit";
            } else {
                memcpy(otaUploadBuf + otaUploadLen, up.buf, up.currentSize);
                otaUploadLen += up.currentSize;
            }
        }
    } else if (up.status == UPLOAD_FILE_ABORTED) {
        if (otaUploadBuf) { free(otaUploadBuf); otaUploadBuf = nullptr; }
        otaUploadLen = 0;
        otaUploadErr = true;
        otaUploadErrMsg = "Upload aborted";
    }
}

static void handleStm32FlashDone() {
    if (otaUploadErr || !otaUploadBuf || otaUploadLen == 0) {
        if (otaUploadBuf) { free(otaUploadBuf); otaUploadBuf = nullptr; }
        otaUploadLen = 0;
        sendJsonMsg(400, false, otaUploadErr ? otaUploadErrMsg : String("No firmware file uploaded"));
        return;
    }
    emergencyStop(true);
    String err;
    bool ok = stm32FlashImage(otaUploadBuf, otaUploadLen, onOtaProgress, err);
    free(otaUploadBuf);
    otaUploadBuf = nullptr;
    otaUploadLen = 0;
    updateBaseStatus(true);
    drawScreen(true);
    sendJsonMsg(ok ? 200 : 400, ok, ok ? String(stm32OtaMsg) : err);
}

static void handleStm32Catch() {
    emergencyStop(true);
    String msg;
    bool ok = stm32CatchBootloader(5000, msg);
    updateBaseStatus(true);
    drawScreen(true);
    sendJsonMsg(ok ? 200 : 408, ok, msg);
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
    startAutoTurn(deg);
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
    if (server.hasArg("chg_boost")) {
        bool want = (server.arg("chg_boost") == "1" || server.arg("chg_boost") == "true");
        if (want && (!hasChargeBoost() || !baseConnected || M5.Power.getVBUSVoltage() < 4200)) {
            server.send(409, "application/json",
                        "{\"ok\":false,\"msg\":\"Requires docked RoverC base and USB power\"}");
            return;
        }
        setChargeBoost(want, "web");
    }
    drawScreen(true);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleServo() {
    if (!ROBOT_HAS_SERVOS) {
        server.send(400, "application/json", "{\"ok\":false}");
        return;
    }
    int ch = server.hasArg("ch") ? server.arg("ch").toInt() : 0;
    int angle = server.hasArg("angle") ? server.arg("angle").toInt() : 90;
    if (ch < 0) ch = 0;
    if (ch > 1) ch = 1;
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    servoAngles[ch] = static_cast<uint8_t>(angle);
    robotSetServo(static_cast<uint8_t>(ch), servoAngles[ch]);
    server.send(200, "application/json", "{\"ok\":true}");
}

static uint32_t parseHexColor(const String& s) {
    const char* p = s.c_str();
    if (*p == '#') p++;
    return static_cast<uint32_t>(strtoul(p, nullptr, 16)) & 0xFFFFFF;
}

static void handleLed() {
    if (!ROBOT_HAS_LEDS) {
        server.send(400, "application/json", "{\"ok\":false}");
        return;
    }
    if (server.hasArg("l")) ledColors[0] = parseHexColor(server.arg("l"));
    if (server.hasArg("r")) ledColors[1] = parseHexColor(server.arg("r"));
    robotSetLeds(ledColors[0], ledColors[1]);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleTuning() {
    if (!customStm32) {
        server.send(400, "application/json", "{\"ok\":false}");
        return;
    }
    if (server.hasArg("brake")) {
        int v = server.arg("brake").toInt();
        tuneBrake = (v != 0) ? 1 : 0;
        robotWriteReg8(STM32_REG_BRAKE, tuneBrake);
    }
    if (server.hasArg("db")) {
        int v = server.arg("db").toInt();
        if (v < 0) v = 0;
        if (v > 60) v = 60;
        tuneDeadband = static_cast<uint8_t>(v);
        robotWriteReg8(STM32_REG_DEADBAND, tuneDeadband);
    }
    if (server.hasArg("slew")) {
        int v = server.arg("slew").toInt();
        if (v < 1) v = 1;
        if (v > 100) v = 100;
        tuneSlew = static_cast<uint8_t>(v);
        robotWriteReg8(STM32_REG_SLEW, tuneSlew);
    }
    if (server.hasArg("vcomp")) {
        int v = server.arg("vcomp").toInt();
        tuneVcomp = (v != 0) ? 1 : 0;
        robotWriteReg8(STM32_REG_VCOMP, tuneVcomp);
    }
    if (server.hasArg("vnom")) {
        int v = server.arg("vnom").toInt();
        if (v < 60) v = 60;
        if (v > 84) v = 84;
        tuneVnom20x = static_cast<uint8_t>(v);
        robotWriteReg8(STM32_REG_VNOM, tuneVnom20x);
    }
    if (server.hasArg("filt")) {
        int v = server.arg("filt").toInt();
        if (v < 1) v = 1;
        if (v > 7) v = 7;
        tuneAdcFilt = static_cast<uint8_t>(v);
        robotWriteReg8(STM32_REG_ADC_FILT, tuneAdcFilt);
    }
    Serial.printf("[TUNE] brake=%u db=%u slew=%u vcomp=%u vnom=%.2fV filt=%u\n",
                  tuneBrake, tuneDeadband, tuneSlew, tuneVcomp, tuneVnom20x / 20.0f, tuneAdcFilt);
    server.send(200, "application/json", "{\"ok\":true}");
}

static void handleStatus() {
    int32_t bat = M5.Power.getBatteryLevel();
    auto chg = M5.Power.isCharging();
    int32_t curMa = M5.Power.getBatteryCurrent();
    int16_t vbusMv = M5.Power.getVBUSVoltage();
    const char* chgStr = getChargeStateStr(chg, bat, vbusMv);
    float baseV = (ROBOT_HAS_BASE_BATT && baseConnected) ? robotGetBaseVoltage() : -1.0f;

    const char* stm32Mode = !baseConnected ? "none"
                            : (stm32Sig == STM32_BOOT_FW_SIG ? "boot"
                               : (customStm32 ? "app" : "stock"));
    char cleanOtaMsg[96];
    snprintf(cleanOtaMsg, sizeof(cleanOtaMsg), "%s", stm32OtaMsg);
    for (char* p = cleanOtaMsg; *p; p++) {
        if (*p == '"' || *p == '\\') *p = '\'';
    }

    char buf[780];
    snprintf(buf, sizeof(buf),
             "{\"robot\":\"%s\",\"has_servos\":%s,\"has_leds\":%s,"
             "\"battery\":%ld,\"charge\":\"%s\",\"current_ma\":%ld,\"base_v\":%.2f,"
             "\"x\":%d,\"y\":%d,\"z\":%d,\"s0\":%u,\"s1\":%u,\"clients\":%d,"
             "\"imu\":%s,\"heading\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"tilt\":%.1f,"
             "\"hh\":%s,\"safe\":%s,\"tripped\":%s,\"reason\":\"%s\",\"turning\":%s,"
             "\"custom_fw\":%s,\"brake\":%u,\"db\":%u,\"slew\":%u,\"vcomp\":%u,\"vnom\":%u,\"filt\":%u,"
             "\"stm32_mode\":\"%s\",\"stm32_sig\":%u,\"bundled_bytes\":%lu,"
             "\"ota_busy\":%s,\"ota_pct\":%d,\"ota_msg\":\"%s\","
             "\"has_chg_boost\":%s,\"chg_boost\":%s}",
             ROBOT_NAME,
             ROBOT_HAS_SERVOS ? "true" : "false",
             ROBOT_HAS_LEDS ? "true" : "false",
             (long)bat, chgStr, (long)curMa, baseV,
             curX, curY, outZ, servoAngles[0], servoAngles[1], WiFi.softAPgetStationNum(),
             imuReady ? "true" : "false", headingDeg, pitchDeg, rollDeg, tiltDeg,
             headingHoldEnabled ? "true" : "false",
             safetyEnabled ? "true" : "false",
             safetyTripped ? "true" : "false",
             safetyReason,
             autoTurnActive ? "true" : "false",
             customStm32 ? "true" : "false",
             tuneBrake, tuneDeadband, tuneSlew, tuneVcomp, tuneVnom20x, tuneAdcFilt,
             stm32Mode, stm32Sig, (unsigned long)BUNDLED_STM32_FW_LEN,
             stm32OtaBusy ? "true" : "false", (int)stm32OtaPct, cleanOtaMsg,
             hasChargeBoost() ? "true" : "false",
             chargeBoostEnabled ? "true" : "false");
    server.send(200, "application/json", buf);
}

static void handleNotFound() {
    server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
    server.send(302, "text/plain", "");
}

static void probeI2C() {
    Serial.println("[I2C] Scanning HAT bus (SDA=0, SCL=26)...");
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            Serial.printf("[I2C] Found device at 0x%02X\n", addr);
            found++;
        }
    }
    if (found == 0) {
        Serial.println("[I2C] No devices found (is base switch ON?)");
        return;
    }

    Wire.beginTransmission(0x38);
    if (Wire.endTransmission() != 0) return;

    Serial.println("[I2C] Dumping 0x38 registers 0x00..0xFF:");
    for (uint16_t row = 0; row < 256; row += 16) {
        Serial.printf("[I2C] %02X:", (unsigned)row);
        for (uint16_t col = 0; col < 16; col++) {
            uint8_t reg = static_cast<uint8_t>(row + col);
            Wire.beginTransmission(0x38);
            Wire.write(reg);
            if (Wire.endTransmission(false) == 0 && Wire.requestFrom((uint8_t)0x38, (uint8_t)1) == 1) {
                Serial.printf(" %02X", Wire.read());
            } else {
                Serial.print(" --");
            }
        }
        Serial.println();
    }
}

static void toggleAuxFeature() {
    if (stm32OtaBusy || stm32Sig == STM32_BOOT_FW_SIG) return;
    if (ROBOT_HAS_SERVOS) {
        gripperClosed = !gripperClosed;
        servoAngles[0] = gripperClosed ? 90 : 10;
        robotSetServo(0, servoAngles[0]);
    } else if (ROBOT_HAS_LEDS) {
        static const uint32_t presets[] = {0x000000, 0x002840, 0x004000, 0x400000, 0x303030};
        ledPresetIdx = (ledPresetIdx + 1) % 5;
        ledColors[0] = ledColors[1] = presets[ledPresetIdx];
        robotSetLeds(ledColors[0], ledColors[1]);
    }
}

static void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
    if (len != sizeof(RcCmdPacket)) return;
    RcCmdPacket pkt;
    memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic != RC_MAGIC || pkt.type != RC_PKT_CMD || pkt.target_id != MY_RC_TARGET_ID) return;
    if (pkt.crc16 != rcCrc16((const uint8_t*)&pkt, sizeof(pkt) - sizeof(pkt.crc16))) return;

    portENTER_CRITICAL(&rcMux);
    memcpy(&rcRxCmd, &pkt, sizeof(pkt));
    if (info && info->src_addr) {
        if (memcmp(rcCtrlMac, info->src_addr, 6) != 0) {
            memcpy(rcCtrlMac, info->src_addr, 6);
            rcCtrlMacPending = true;
        }
    }
    rcRxPending = true;
    portEXIT_CRITICAL(&rcMux);
}

static void registerUnicastPeer(const uint8_t* mac) {
    if (esp_now_is_peer_exist(mac)) {
        rcCtrlPeerAdded = true;
        return;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        peer.ifidx = WIFI_IF_AP;
        esp_now_add_peer(&peer);
    }
    rcCtrlPeerAdded = esp_now_is_peer_exist(mac);
    Serial.printf("[RC] Unicast peer %02X:%02X:%02X:%02X:%02X:%02X (%s)\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  rcCtrlPeerAdded ? "OK" : "FAIL");
}

static void initEspNow() {
    esp_wifi_set_channel(RC_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_ps(WIFI_PS_NONE);
    if (esp_now_init() != ESP_OK) {
        Serial.println("[RC] esp_now_init failed");
        return;
    }
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, RC_BROADCAST_MAC, 6);
    peer.channel = 0;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        peer.ifidx = WIFI_IF_AP;
        esp_now_add_peer(&peer);
    }
    Serial.printf("[RC] ESP-NOW ready (target=%u, ch=%u, PS=NONE)\n", MY_RC_TARGET_ID, RC_WIFI_CHANNEL);
}

static void processEspNow() {
    bool hasPkt = false;
    bool newPeer = false;
    uint8_t peerMac[6] = {};
    RcCmdPacket cmd = {};
    portENTER_CRITICAL(&rcMux);
    if (rcRxPending) {
        memcpy(&cmd, &rcRxCmd, sizeof(cmd));
        rcRxPending = false;
        hasPkt = true;
    }
    if (rcCtrlMacPending) {
        memcpy(peerMac, rcCtrlMac, 6);
        rcCtrlMacPending = false;
        newPeer = true;
    }
    portEXIT_CRITICAL(&rcMux);

    if (newPeer) {
        rcCtrlPeerAdded = false;
        registerUnicastPeer(peerMac);
    }

    uint32_t nowMs = millis();
    if (hasPkt) {
        if (!rcConnected) {
            rcConnected = true;
            rcSeqInit = false;
            rcRxCount = 0;
            rcDropCount = 0;
            rcMaxGapMs = 0;
            rcLastLogMs = nowMs;
            Serial.println("[RC] Controller connected");
        } else {
            uint32_t gap = nowMs - rcLastRxMs;
            if (gap > rcMaxGapMs) rcMaxGapMs = gap;
        }
        rcLastRxMs = nowMs;
        rcRxCount++;
        if (rcSeqInit) {
            uint16_t delta = (uint16_t)(cmd.seq - rcLastSeq);
            if (delta > 1 && delta < 100) {
                rcDropCount += (uint16_t)(delta - 1);
            }
        }
        rcLastSeq = cmd.seq;
        rcSeqInit = true;

        if (!rcActionInit || cmd.action_id != rcLastActionId) {
            rcLastActionId = cmd.action_id;
            rcActionInit = true;
            if (cmd.action_flags != 0) {
                Serial.printf("[RC] t=%lu ACT id=%u flags=0x%02X seq=%u\n",
                              (unsigned long)nowMs, cmd.action_id, cmd.action_flags, cmd.seq);
            }
            if (cmd.action_flags & RC_FLAG_ESTOP) {
                rcDriving = false;
                emergencyStop(true);
                drawScreen(true);
            }
            if (cmd.action_flags & RC_FLAG_AUX_TOGGLE) {
                toggleAuxFeature();
                drawScreen(true);
            }
            if (cmd.action_flags & RC_FLAG_HH_TOGGLE) {
                headingHoldEnabled = !headingHoldEnabled;
                targetHeadingDeg = headingDeg;
                drawScreen(true);
            }
            if (cmd.action_flags & RC_FLAG_CAL_IMU) {
                calibrateImu();
                drawScreen(true);
            }
            if (!(cmd.action_flags & RC_FLAG_ESTOP)) {
                if (cmd.action_flags & RC_FLAG_TURN_LEFT_90) {
                    startAutoTurn(-90.0f);
                } else if (cmd.action_flags & RC_FLAG_TURN_RIGHT_90) {
                    startAutoTurn(90.0f);
                } else if (cmd.action_flags & RC_FLAG_TURN_180) {
                    startAutoTurn(180.0f);
                }
            }
        }

        if (cmd.x != 0 || cmd.y != 0 || cmd.z != 0) {
            if (!rcDriving) {
                Serial.printf("[RC] t=%lu DRV START xyz=(%d,%d,%d)\n",
                              (unsigned long)nowMs, cmd.x, cmd.y, cmd.z);
            }
            rcDriving = true;
            applyUserDrive(clampSpeed(cmd.x), clampSpeed(cmd.y), clampSpeed(cmd.z));
        } else if (rcDriving) {
            rcDriving = false;
            Serial.printf("[RC] t=%lu DRV STOP\n", (unsigned long)nowMs);
            applyUserDrive(0, 0, 0);
        }
    }

    if (rcDriving && (nowMs - rcLastRxMs > WATCHDOG_MS)) {
        rcDriving = false;
        emergencyStop(false);
    }
    if (rcConnected && (nowMs - rcLastRxMs > 3000)) {
        rcConnected = false;
        Serial.println("[RC] Controller disconnected");
    }
    if (rcConnected && (nowMs - rcLastLogMs >= 2000)) {
        rcLastLogMs = nowMs;
        Serial.printf("[RC] rx=%u/2s drops=%u maxGap=%lums maxLoop=%luus xyz=(%d,%d,%d) hdg=%.1f tgt=%.1f\n",
                      rcRxCount, rcDropCount, (unsigned long)rcMaxGapMs,
                      (unsigned long)rcMaxLoopUs, curX, curY, outZ, headingDeg, targetHeadingDeg);
        rcRxCount = 0;
        rcDropCount = 0;
        rcMaxGapMs = 0;
        rcMaxLoopUs = 0;
    }

    if (!stm32OtaBusy && (nowMs - rcLastTelemMs >= 250)) {
        rcLastTelemMs = nowMs;
        RcTelemPacket t = {};
        t.magic = RC_MAGIC;
        t.type = RC_PKT_TELEM;
        t.robot_id = MY_RC_TARGET_ID;
        int32_t bat = M5.Power.getBatteryLevel();
        t.battery_pct = (int8_t)((bat < 0) ? 0 : (bat > 100 ? 100 : bat));
        uint8_t fl = 0;
        if (baseConnected) fl |= RC_STAT_BASE_OK;
        if (customStm32) fl |= RC_STAT_CUSTOM_A3;
        if (headingHoldEnabled) fl |= RC_STAT_HH_ON;
        if (safetyTripped) fl |= RC_STAT_TRIPPED;
        if (M5.Power.isCharging() == m5::Power_Class::is_charging) fl |= RC_STAT_CHARGING;
        if (autoTurnActive) fl |= RC_STAT_TURNING;
        t.flags = fl;
        float baseV = (ROBOT_HAS_BASE_BATT && baseConnected) ? robotGetBaseVoltage() : -1.0f;
        t.base_mv = (baseV > 0.0f) ? (int16_t)lroundf(baseV * 1000.0f) : -1;
        t.heading_10x = (int16_t)lroundf(headingDeg * 10.0f);
        t.tilt_10x = (int16_t)lroundf(tiltDeg * 10.0f);
        t.servo0 = servoAngles[0];
        t.crc16 = rcCrc16((const uint8_t*)&t, sizeof(t) - sizeof(t.crc16));
        if (rcConnected && rcCtrlPeerAdded) {
            esp_now_send(rcCtrlMac, (const uint8_t*)&t, sizeof(t));
        }
        if (!rcConnected || (nowMs - rcLastBcastMs >= 1000)) {
            rcLastBcastMs = nowMs;
            esp_now_send(RC_BROADCAST_MAC, (const uint8_t*)&t, sizeof(t));
        }
    }
}

void setup() {
    auto cfg = M5.config();
    M5.begin(cfg);
    if (hasChargeBoost()) {
        M5.Power.setChargeCurrent(100);
    }
    M5.Display.setRotation(0);

    Serial.begin(115200);
    Serial.printf("\n[%s] Booting...\n", ROBOT_NAME);

    baseConnected = robotBegin();
    Serial.printf("[%s] I2C Base (0x38): %s\n", ROBOT_NAME, baseConnected ? "OK" : "NOT FOUND (check rear switch)");
    updateBaseStatus(true);
    if (baseConnected && stm32Sig != STM32_BOOT_FW_SIG) {
        robotSetSpeed(0, 0, 0);
        if (ROBOT_HAS_SERVOS) {
            robotSetServo(0, servoAngles[0]);
            robotSetServo(1, servoAngles[1]);
        }
        if (ROBOT_HAS_LEDS) {
            robotSetLeds(ledColors[0], ledColors[1]);
        }
    }

    calibrateImu();

    WiFi.persistent(false);
    WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_AP_STA);
    WiFi.disconnect(false, true);
    WiFi.setSleep(false);
    WiFi.softAP(ROBOT_AP_SSID, ROBOT_AP_PASS, RC_WIFI_CHANNEL);
    IPAddress apIP = WiFi.softAPIP();
    Serial.printf("[%s] AP Started: %s (%s, ch=%u)\n", ROBOT_NAME, ROBOT_AP_SSID, apIP.toString().c_str(), RC_WIFI_CHANNEL);
    initEspNow();

    dnsServer.start(DNS_PORT, "*", apIP);

    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/drive", HTTP_POST, handleDrive);
    server.on("/api/stop", HTTP_POST, handleStop);
    server.on("/api/turn", HTTP_POST, handleTurn);
    server.on("/api/calibrate", HTTP_POST, handleCalibrate);
    server.on("/api/config", HTTP_POST, handleConfig);
    server.on("/api/servo", HTTP_POST, handleServo);
    server.on("/api/led", HTTP_POST, handleLed);
    server.on("/api/tuning", HTTP_POST, handleTuning);
    server.on("/api/stm32/flash_bundled", HTTP_POST, handleStm32FlashBundled);
    server.on("/api/stm32/flash", HTTP_POST, handleStm32FlashDone, handleStm32FlashUpload);
    server.on("/api/stm32/catch", HTTP_POST, handleStm32Catch);
    server.on("/api/status", HTTP_GET, handleStatus);
    server.onNotFound(handleNotFound);
    server.begin();

    drawStaticScreen();
    drawScreen(true);
    logPowerTelemetry();
    lastPowerLogMs = millis();
}

void loop() {
    uint32_t loopStartUs = micros();
    M5.update();
    dnsServer.processNextRequest();
    server.handleClient();
    processEspNow();

    updateImuAndControl();

    // Physical button A: Emergency Stop (and clears safety trip)
    if (M5.BtnA.wasPressed()) {
        emergencyStop(true);
        drawScreen(true);
    }

    // Physical button B: Toggle Gripper (RoverC-Pro) or cycle RGB LEDs (BugC2)
    if (M5.BtnB.wasPressed()) {
        toggleAuxFeature();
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

    // Poll base presence, charge safety, and log power telemetry every 2 s
    if (millis() - lastPowerLogMs >= 2000) {
        lastPowerLogMs = millis();
        updateBaseStatus(false);
        enforceChargeBoostSafety();
        logPowerTelemetry();
    }

    // Serial commands: 'p'=I2C probe, 'f'=flash bundled STM32 FW over I2C, 'b'=enter bootloader, 'c'=toggle charge boost
    while (Serial.available()) {
        int c = Serial.read();
        if (c == 'p' || c == 'P') {
            probeI2C();
        } else if (c == 'c' || c == 'C') {
            setChargeBoost(!chargeBoostEnabled, "serial");
            drawScreen(true);
        } else if (c == 'f' || c == 'F') {
            String err;
            Serial.printf("[STM32-OTA] Starting bundled I2C flash (%lu B)...\n",
                          (unsigned long)BUNDLED_STM32_FW_LEN);
            if (runBundledStm32Ota(err)) {
                Serial.printf("[STM32-OTA] SUCCESS: %s\n", stm32OtaMsg);
            } else {
                Serial.printf("[STM32-OTA] FAILED: %s\n", err.c_str());
            }
        } else if (c == 'b' || c == 'B') {
            String err;
            if (stm32EnterBootloader(err)) {
                updateBaseStatus(true);
                drawScreen(true);
            } else {
                Serial.printf("[STM32-OTA] Bootloader enter failed: %s\n", err.c_str());
            }
        }
    }

    uint32_t loopDt = micros() - loopStartUs;
    if (loopDt > rcMaxLoopUs) rcMaxLoopUs = loopDt;
}
