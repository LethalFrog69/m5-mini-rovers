#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "robot_hal.h"

#if defined(ROBOT_BUGC2)
  #include "bundled_stm32_bugc2.h"
#else
  #include "bundled_stm32_roverc.h"
#endif

// Must match bugc2-stm32-fw/include/bootloader_proto.h
static constexpr uint32_t STM32_APP_META_OFFSET = 0x00C0U;
static constexpr uint32_t STM32_APP_META_MAGIC  = 0x4D354657U; // "M5FW"
static constexpr uint16_t STM32_PAGE_SIZE       = 1024U;
static constexpr uint8_t  STM32_BL_START_PAGE   = 2U;

static constexpr uint8_t STM32_REG_BOOTLOADER   = 0xFDU;
static constexpr uint8_t STM32_BL_UNLOCK_1      = 0xB0U;
static constexpr uint8_t STM32_BL_UNLOCK_2      = 0x07U;

static constexpr uint8_t BL_CMD_PAGE_DATA       = 0x10U;
static constexpr uint8_t BL_CMD_COMMIT_PAGE     = 0x20U;
static constexpr uint8_t BL_CMD_CLEAR_BUF       = 0x21U;
static constexpr uint8_t BL_CMD_CTRL            = 0xF0U;
static constexpr uint8_t BL_CTRL_STAY           = 0x01U;
static constexpr uint8_t BL_CTRL_BOOT           = 0x02U;

static constexpr uint8_t BL_STATUS_OK              = 0x00U;
static constexpr uint8_t BL_STATUS_BUSY            = 0x01U;
static constexpr uint8_t BL_STATUS_ERR_CRC         = 0x02U;
static constexpr uint8_t BL_STATUS_ERR_RANGE       = 0x03U;
static constexpr uint8_t BL_STATUS_ERR_FLASH       = 0x04U;
static constexpr uint8_t BL_STATUS_ERR_APP_INVALID = 0x05U;

static volatile bool stm32OtaBusy = false;
static volatile int  stm32OtaPct  = 0;
static char          stm32OtaMsg[96] = "Idle";

static inline void stm32SetOtaState(int pct, const char* msg) {
    stm32OtaPct = pct;
    snprintf(stm32OtaMsg, sizeof(stm32OtaMsg), "%s", msg);
    Serial.printf("[STM32-OTA] (%3d%%) %s\n", pct, msg);
}

static inline uint32_t stm32Crc32Update(uint32_t crc, uint8_t b) {
    crc ^= b;
    for (uint8_t k = 0; k < 8; k++) {
        crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
    return crc;
}

static inline uint32_t stm32Crc32Buf(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        crc = stm32Crc32Update(crc, data[i]);
    }
    return ~crc;
}

static inline uint32_t stm32ReadU32LE(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline bool stm32WriteBytes(uint8_t reg, const uint8_t* buf, size_t len) {
    Wire.beginTransmission(STM32_I2C_ADDR);
    Wire.write(reg);
    if (len > 0 && buf != nullptr) {
        Wire.write(buf, len);
    }
    return Wire.endTransmission() == 0;
}

static inline bool stm32ReadBytes(uint8_t reg, uint8_t* buf, size_t len) {
    Wire.beginTransmission(STM32_I2C_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(STM32_I2C_ADDR, (uint8_t)len) != (int)len) return false;
    for (size_t i = 0; i < len; i++) {
        buf[i] = Wire.read();
    }
    return true;
}

static inline bool stm32ValidateImage(const uint8_t* data, size_t len, String& err) {
    size_t maxApp = ROBOT_HAS_BASE_BATT ? (14U * 1024U) : (62U * 1024U);
    if (data == nullptr || len < STM32_APP_META_OFFSET + 16U || len > maxApp) {
        err = String("Invalid image length: ") + len + " B";
        return false;
    }
    const uint8_t* meta = data + STM32_APP_META_OFFSET;
    uint32_t magic = stm32ReadU32LE(meta);
    if (magic != STM32_APP_META_MAGIC) {
        err = "Missing M5FW header (not an OTA STM32 image)";
        return false;
    }
    uint8_t boardId = meta[4];
    if (boardId != ROBOT_STM32_BOARD_ID) {
        err = String("Wrong robot image (expected '") + (char)ROBOT_STM32_BOARD_ID +
              "', got '" + (char)boardId + "')";
        return false;
    }
    uint32_t imgSize = stm32ReadU32LE(meta + 8);
    if (imgSize != len) {
        err = String("Size mismatch: header=") + imgSize + " actual=" + len;
        return false;
    }
    uint32_t expectedCrc = stm32ReadU32LE(meta + 12);
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        if (i >= STM32_APP_META_OFFSET + 12U && i < STM32_APP_META_OFFSET + 16U) continue;
        crc = stm32Crc32Update(crc, data[i]);
    }
    crc = ~crc;
    if (crc != expectedCrc) {
        err = "Image CRC-32 check failed";
        return false;
    }
    return true;
}

static inline bool stm32CatchBootloader(uint32_t timeoutMs, String& msg) {
    uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        uint8_t sig = robotReadFwSig();
        if (sig == STM32_BOOT_FW_SIG) {
            robotWriteReg8(BL_CMD_CTRL, BL_CTRL_STAY);
            uint8_t info[8] = {0};
            if (stm32ReadBytes(0x00, info, 8) && info[0] == STM32_BOOT_FW_SIG) {
                char buf[80];
                snprintf(buf, sizeof(buf), "Bootloader caught (board=%c, %uKB, page>=%u)",
                         info[2], info[3], info[4]);
                msg = buf;
                return true;
            }
        }
        delay(15);
    }
    msg = "Timed out waiting for STM32 bootloader (0xB0)";
    return false;
}

static inline bool stm32EnterBootloader(String& err) {
    uint8_t sig = robotReadFwSig();
    if (sig == STM32_BOOT_FW_SIG) {
        robotWriteReg8(BL_CMD_CTRL, BL_CTRL_STAY);
        return true;
    }
    if (sig == STM32_CUSTOM_FW_SIG) {
        stm32SetOtaState(2, "Requesting bootloader entry (0xFD)...");
        if (!robotWriteReg8(STM32_REG_BOOTLOADER, STM32_BL_UNLOCK_1) ||
            !robotWriteReg8(STM32_REG_BOOTLOADER, STM32_BL_UNLOCK_2)) {
            err = "Failed to send 0xFD bootloader unlock sequence";
            return false;
        }
        delay(45);
        if (stm32CatchBootloader(750, err)) {
            return true;
        }
        err = "STM32 did not enter bootloader (install 2KB bootloader via SWD first)";
        return false;
    }
    if (sig == 0) {
        err = "No STM32 found at 0x38 (check rear switch)";
    } else {
        err = String("Stock/old STM32 (0xFE=0x") + String(sig, HEX) +
              "); install 2KB bootloader once via SWD";
    }
    return false;
}

typedef void (*Stm32OtaProgressFn)(int pct, const char* msg);

static inline bool stm32FlashImage(const uint8_t* data, size_t len, Stm32OtaProgressFn uiCb, String& err) {
    if (stm32OtaBusy) {
        err = "OTA already in progress";
        return false;
    }
    stm32OtaBusy = true;
    auto updateUi = [&](int pct, const char* msg) {
        stm32SetOtaState(pct, msg);
        if (uiCb) uiCb(pct, msg);
    };

    if (!stm32ValidateImage(data, len, err)) {
        updateUi(0, err.c_str());
        stm32OtaBusy = false;
        return false;
    }

    if (!stm32EnterBootloader(err)) {
        updateUi(0, err.c_str());
        stm32OtaBusy = false;
        return false;
    }

    uint8_t info[8] = {0};
    if (!stm32ReadBytes(0x00, info, 8) || info[0] != STM32_BOOT_FW_SIG) {
        err = "Failed to read bootloader INFO block";
        updateUi(0, err.c_str());
        stm32OtaBusy = false;
        return false;
    }

    uint8_t boardId = info[2];
    uint8_t flashKb = info[3];
    uint8_t startPg = info[4];
    Serial.printf("[STM32-OTA] BL v%u board=%c flash=%uKB app_page>=%u flags=0x%02X\n",
                  info[1], boardId, flashKb, startPg, info[7]);

    if (boardId != ROBOT_STM32_BOARD_ID || startPg != STM32_BL_START_PAGE) {
        err = "Bootloader board/layout mismatch";
        updateUi(0, err.c_str());
        stm32OtaBusy = false;
        return false;
    }

    size_t maxAvail = (size_t)(flashKb - startPg) * STM32_PAGE_SIZE;
    if (len > maxAvail) {
        err = "Image exceeds available flash";
        updateUi(0, err.c_str());
        stm32OtaBusy = false;
        return false;
    }

    uint16_t totalPages = (uint16_t)((len + STM32_PAGE_SIZE - 1U) / STM32_PAGE_SIZE);
    uint8_t pageBuf[STM32_PAGE_SIZE];

    for (uint16_t p = 0; p < totalPages; p++) {
        uint8_t physPage = (uint8_t)(startPg + p);
        size_t offset = (size_t)p * STM32_PAGE_SIZE;
        size_t copyLen = len - offset;
        if (copyLen > STM32_PAGE_SIZE) copyLen = STM32_PAGE_SIZE;

        memset(pageBuf, 0xFF, sizeof(pageBuf));
        memcpy(pageBuf, data + offset, copyLen);
        uint32_t pageCrc = stm32Crc32Buf(pageBuf, STM32_PAGE_SIZE);

        char msg[64];
        snprintf(msg, sizeof(msg), "Flashing page %u/%u...", p + 1, totalPages);
        int pct = 5 + ((p * 88) / totalPages);
        updateUi(pct, msg);

        bool pageOk = false;
        uint8_t lastErr = 0xFF;

        for (uint8_t attempt = 0; attempt < 2 && !pageOk; attempt++) {
            uint8_t clr = 1;
            if (!stm32WriteBytes(BL_CMD_CLEAR_BUF, &clr, 1)) {
                lastErr = 0xFE;
                delay(15);
                continue;
            }

            bool chunkOk = true;
            for (uint16_t off = 0; off < STM32_PAGE_SIZE; off += 32U) {
                uint8_t pkt[34];
                pkt[0] = (uint8_t)(off & 0xFFU);
                pkt[1] = (uint8_t)(off >> 8);
                memcpy(&pkt[2], &pageBuf[off], 32U);
                if (!stm32WriteBytes(BL_CMD_PAGE_DATA, pkt, sizeof(pkt))) {
                    chunkOk = false;
                    lastErr = 0xFD;
                    break;
                }
            }
            if (!chunkOk) {
                delay(15);
                continue;
            }

            uint8_t commit[5] = {
                physPage,
                (uint8_t)(pageCrc & 0xFFU),
                (uint8_t)((pageCrc >> 8) & 0xFFU),
                (uint8_t)((pageCrc >> 16) & 0xFFU),
                (uint8_t)((pageCrc >> 24) & 0xFFU)
            };
            if (!stm32WriteBytes(BL_CMD_COMMIT_PAGE, commit, sizeof(commit))) {
                lastErr = 0xFC;
                delay(15);
                continue;
            }

            delay(25);
            uint32_t waitStart = millis();
            while (millis() - waitStart < 600U) {
                uint8_t st[2] = {BL_STATUS_BUSY, 0xFFU};
                if (stm32ReadBytes(0x05, st, 2)) {
                    if (st[0] == BL_STATUS_OK && st[1] == physPage) {
                        pageOk = true;
                        break;
                    }
                    if (st[0] != BL_STATUS_BUSY) {
                        lastErr = st[0];
                        break;
                    }
                }
                delay(10);
            }
        }

        if (!pageOk) {
            snprintf(msg, sizeof(msg), "Page %u commit failed (err=0x%02X)", physPage, lastErr);
            err = msg;
            updateUi(pct, err.c_str());
            stm32OtaBusy = false;
            return false;
        }
    }

    updateUi(95, "Verifying & booting STM32 app...");
    uint8_t bootCmd = BL_CTRL_BOOT;
    stm32WriteBytes(BL_CMD_CTRL, &bootCmd, 1);

    delay(320);
    uint32_t bootStart = millis();
    while (millis() - bootStart < 1200U) {
        if (robotReadFwSig() == STM32_CUSTOM_FW_SIG) {
            err = "";
            updateUi(100, "STM32 update complete (0xA3 active)");
            stm32OtaBusy = false;
            return true;
        }
        delay(25);
    }

    uint8_t postSig = robotReadFwSig();
    uint8_t postStatus = 0xFF;
    robotReadReg8(0x05, &postStatus);
    err = String("Boot verify failed (0xFE=0x") + String(postSig, HEX) +
          " status=0x" + String(postStatus, HEX) + ")";
    updateUi(95, err.c_str());
    stm32OtaBusy = false;
    return false;
}
