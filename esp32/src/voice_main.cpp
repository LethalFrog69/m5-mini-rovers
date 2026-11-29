// M5Stack StickS3 offline voice controller for RoverC-Pro / BugC2.
//
// Speech recognition runs fully on-device with Espressif ESP-SR (direct AFE + WakeNet9 +
// MultiNet7 API for full audio/VAD/decoder visibility over Serial):
//   WakeNet9 "Hi ESP"  ->  MultiNet7 (English) command phrases below.
// Audio comes from the StickS3 ES8311 codec via M5Unified's Mic_Class and is streamed
// into ESP-SR through a FreeRTOS stream buffer. Recognised commands become timed moves
// sent with the existing ESP-NOW RC protocol (rc_protocol.h), so the robots need no changes.
//
// Controls:
//   "Hi ESP"            -> listen for commands (~6 s window, each command re-arms it)
//   BtnA click          -> push-to-talk (skip wake word) / stop the current move
//   BtnA hold           -> E-STOP + clear robot safety trip
//   BtnB click          -> swap robot (RoverC-Pro <-> BugC2)
//   BtnB hold           -> toggle ALWAYS-LISTEN (no wake word needed)

#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_partition.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/stream_buffer.h>
#include <math.h>
#include "rc_protocol.h"

extern "C" {
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "model_path.h"
#include "flite_g2p.h"
}

// ---------------------------------------------------------------------------------------
// Tuning
// ---------------------------------------------------------------------------------------
static constexpr uint32_t SR_SAMPLE_RATE     = 16000; // ESP-SR requires 16 kHz / 16-bit mono
static constexpr size_t   MIC_BLOCK_SAMPLES  = 256;   // 16 ms per capture block
static constexpr size_t   MIC_STREAM_BYTES   = 16384; // ~0.5 s of audio slack
static constexpr uint8_t  MIC_GAIN_DEFAULT   = 4;     // M5Unified magnification (1..32)
static constexpr uint32_t LISTEN_WINDOW_MS   = 5760;  // MultiNet command timeout
static constexpr uint8_t  ES8311_I2C_ADDR    = 0x18;

static constexpr uint16_t MOVE_MS[2]           = {1000 /*RoverC-Pro*/, 500 /*BugC2*/};
static constexpr uint16_t SQUARE_LEG_MS[2]     = {800  /*RoverC-Pro*/, 450 /*BugC2*/};
static constexpr uint16_t PLAY_HOP_MS[2]       = {350  /*RoverC-Pro*/, 220 /*BugC2*/};
static constexpr uint16_t TURN_WAIT_TIMEOUT_MS = 4000; // Matches robot AUTO_TURN_TIMEOUT_MS + margin
static constexpr uint16_t TURN_ACK_TIMEOUT_MS  = 700;  // Bail if robot never reports RC_STAT_TURNING
static const uint8_t      SPEED_LEVELS[3]     = {30, 50, 80};
static const uint8_t      ROT_ROVERC[3]       = {24, 42, 68};
static const uint8_t      ROT_BUGC[3]         = {16, 22, 30};

// ---------------------------------------------------------------------------------------
// Voice commands
// ---------------------------------------------------------------------------------------
enum VoiceCmd : int {
    VC_FORWARD = 0,
    VC_BACK,
    VC_TURN_LEFT,
    VC_TURN_RIGHT,
    VC_SLIDE_LEFT,
    VC_SLIDE_RIGHT,
    VC_TURN_AROUND,
    VC_STOP,
    VC_FASTER,
    VC_SLOWER,
    VC_OPEN_GRIP,
    VC_CLOSE_GRIP,
    VC_LIGHTS,
    VC_HEADING_HOLD,
    VC_CALIBRATE,
    VC_SELECT_ROVER,
    VC_SELECT_BUG,
    VC_PLAY,
    VC_SQUARE,
    VC_COUNT
};

static const char* const VC_NAMES[VC_COUNT] = {
    "FORWARD", "BACK", "TURN LEFT", "TURN RIGHT", "SLIDE LEFT", "SLIDE RIGHT",
    "TURN AROUND", "STOP", "FASTER", "SLOWER", "OPEN GRIP", "CLOSE GRIP", "LIGHTS",
    "HEADING HOLD", "CALIBRATE", "ROVERC-PRO", "BUGC2", "PLAY", "SQUARE"
};

struct SrPhrase {
    int command_id;
    const char* str;
};

// Several phrases may map to the same command id. Phonemes are generated on-device (flite_g2p).
static const SrPhrase SR_COMMANDS[] = {
    {VC_FORWARD,      "go forward"},
    {VC_FORWARD,      "move forward"},
    {VC_FORWARD,      "drive forward"},
    {VC_BACK,         "go back"},
    {VC_BACK,         "move back"},
    {VC_BACK,         "go backward"},
    {VC_BACK,         "reverse"},
    {VC_TURN_LEFT,    "turn left"},
    {VC_TURN_LEFT,    "rotate left"},
    {VC_TURN_RIGHT,   "turn right"},
    {VC_TURN_RIGHT,   "rotate right"},
    {VC_SLIDE_LEFT,   "slide left"},
    {VC_SLIDE_LEFT,   "go left"},
    {VC_SLIDE_RIGHT,  "slide right"},
    {VC_SLIDE_RIGHT,  "go right"},
    {VC_TURN_AROUND,  "turn around"},
    {VC_TURN_AROUND,  "spin around"},
    {VC_STOP,         "stop"},
    {VC_STOP,         "stop now"},
    {VC_STOP,         "halt"},
    {VC_STOP,         "freeze"},
    {VC_STOP,         "emergency stop"},
    {VC_FASTER,       "faster"},
    {VC_FASTER,       "speed up"},
    {VC_FASTER,       "go faster"},
    {VC_SLOWER,       "slower"},
    {VC_SLOWER,       "slow down"},
    {VC_SLOWER,       "go slower"},
    {VC_OPEN_GRIP,    "open gripper"},
    {VC_OPEN_GRIP,    "open the gripper"},
    {VC_OPEN_GRIP,    "open claw"},
    {VC_OPEN_GRIP,    "let go"},
    {VC_CLOSE_GRIP,   "close gripper"},
    {VC_CLOSE_GRIP,   "close the gripper"},
    {VC_CLOSE_GRIP,   "close claw"},
    {VC_CLOSE_GRIP,   "grab it"},
    {VC_LIGHTS,       "change lights"},
    {VC_LIGHTS,       "change color"},
    {VC_LIGHTS,       "next color"},
    {VC_HEADING_HOLD, "heading hold"},
    {VC_HEADING_HOLD, "toggle heading hold"},
    {VC_CALIBRATE,    "calibrate compass"},
    {VC_CALIBRATE,    "reset heading"},
    {VC_SELECT_ROVER, "select rover"},
    {VC_SELECT_ROVER, "switch to rover"},
    {VC_SELECT_BUG,   "select bug"},
    {VC_SELECT_BUG,   "switch to bug"},
    {VC_PLAY,         "play"},
    {VC_SQUARE,       "drive a square"},
    {VC_SQUARE,       "do a square"},
};
static constexpr size_t SR_COMMAND_COUNT = sizeof(SR_COMMANDS) / sizeof(SR_COMMANDS[0]);

// ---------------------------------------------------------------------------------------
// State & Diagnostics
// ---------------------------------------------------------------------------------------
enum SrEvtType : uint8_t {
    EVT_WAKEWORD = 0,
    EVT_WAKEWORD_CHANNEL,
    EVT_COMMAND,
    EVT_TIMEOUT,
};

enum SrModeReq : int {
    SR_REQ_NONE = 0,
    SR_REQ_WAKE = 1,
    SR_REQ_CMD  = 2,
};

struct SrEvt {
    uint8_t event;
    int16_t command;
    int16_t phrase;
    char text[24];
};

static QueueHandle_t srEvtQueue = nullptr;
static StreamBufferHandle_t micStream = nullptr;
static int16_t* micBlocks[2] = {nullptr, nullptr};

static volatile int32_t micPeakHold = 0;
static volatile uint32_t micOverflows = 0;
static volatile uint32_t micUnderruns = 0;
static volatile uint32_t srFeedBlocks = 0;
static uint8_t micGain = MIC_GAIN_DEFAULT;
static uint8_t micOverSampling = 2; // M5Unified default is 2
static m5::input_channel_t micInputChannel = m5::input_channel_t::input_only_right;

// Per-window mic stats (updated in onMicBlock, snapshotted every 2 s in loop)
struct MicStats {
    uint32_t blocks;
    int32_t minSample;
    int32_t maxSample;
    int32_t peak;
    uint64_t sumSq;
    int64_t sumVal;
    uint32_t clipCount;
    uint32_t zeroBlocks;
    int16_t lastSamples[16];
};
static portMUX_TYPE micStatMux = portMUX_INITIALIZER_UNLOCKED;
static MicStats micStats = {0, 32767, -32768, 0, 0, 0, 0, 0, {}};
static int16_t latestSamplesCopy[16] = {};

// ESP-SR direct handles
static srmodel_list_t* srModels = nullptr;
static const esp_afe_sr_iface_t* afeHandle = nullptr;
static esp_afe_sr_data_t* afeData = nullptr;
static const esp_mn_iface_t* multinet = nullptr;
static model_iface_data_t* mnData = nullptr;
static int afeFeedChunk = 0;
static int afeFeedCh = 0;
static TaskHandle_t srFeedTaskHandle = nullptr;
static TaskHandle_t srDetectTaskHandle = nullptr;

// Live AFE/SR stats (updated by srDetectTask)
static volatile bool verboseDebug = true;
static volatile uint32_t srFetchCount = 0;
static volatile float srLastVolDb = -100.0f;
static volatile float srMaxVolDb = -100.0f;
static volatile float srLastRbPct = 0.0f;
static volatile int srLastVad = 0;
static volatile int srRequestedMode = SR_REQ_NONE;
static volatile bool srDrainStream = false;

static bool srReady = false;
static const char* srError = nullptr;
static volatile bool srCommandMode = false;
static volatile uint32_t srListenStartMs = 0;
static volatile bool alwaysListen = false;

static uint8_t activeTarget = RC_TARGET_ROVERC;
static bool autoPickedTarget = false;
static uint8_t speedIdx = 1; // 50 %

static uint16_t cmdSeq = 0;
static uint8_t actionId = 1;
static uint8_t pendingFlags = 0;
static uint8_t pendingRepeat = 0;
static int8_t outX = 0, outY = 0, outZ = 0;

static volatile uint16_t txOkCount = 0;
static volatile uint16_t txFailCount = 0;

// Timed / closed-loop motion sequence
struct Step {
    int8_t x, y, z;
    uint8_t flags; // RC_FLAG_* queued when the step starts
    uint16_t ms;
    bool waitForTurn;
};
static constexpr uint8_t MAX_STEPS = 24;
static Step steps[MAX_STEPS];
static uint8_t stepCount = 0;
static uint8_t stepIdx = 0;
static bool stepStarted = false;
static bool turnSeenBusy = false;
static uint32_t stepStartMs = 0;
static uint32_t stepEndMs = 0;

// UI feedback
static char lastHeard[24] = "";
static char lastNote[32] = "";
static uint32_t lastHeardMs = 0;
static uint16_t lastHeardColor = TFT_YELLOW;
static int stickBatPct = -1;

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

static M5Canvas canvas(&M5.Display);

static inline uint8_t slotOf(uint8_t target) { return (target == RC_TARGET_ROVERC) ? 0 : 1; }
static inline const char* targetName(uint8_t target) {
    return (target == RC_TARGET_ROVERC) ? "ROVERC-PRO" : "BUGC2";
}
static inline bool robotOnline(uint8_t target) {
    const RobotLink& lk = robotLinks[slotOf(target)];
    return lk.lastRxMs != 0 && (millis() - lk.lastRxMs < 1500);
}
static inline const char* inputChanName(m5::input_channel_t ch) {
    switch (ch) {
        case m5::input_channel_t::input_only_right: return "R";
        case m5::input_channel_t::input_only_left:  return "L";
        case m5::input_channel_t::input_stereo:     return "LR";
        default:                                    return "?";
    }
}

// ---------------------------------------------------------------------------------------
// Hardware / Codec diagnostics
// ---------------------------------------------------------------------------------------
static void dumpEs8311AndMicConfig() {
    auto mc = M5.Mic.config();
    Serial.printf("[DIAG] MicCfg: rate=%lu os=%u gain=%u filt=%u ch=%s(%d) port=%d "
                  "pins(mck=%d bck=%d ws=%d din=%d) dma=%ux%u prio=%u core=%u running=%d\n",
                  (unsigned long)mc.sample_rate, mc.over_sampling, mc.magnification,
                  mc.noise_filter_level, inputChanName(mc.input_channel), (int)mc.input_channel,
                  (int)mc.i2s_port, mc.pin_mck, mc.pin_bck, mc.pin_ws, mc.pin_data_in,
                  (unsigned)mc.dma_buf_count, (unsigned)mc.dma_buf_len,
                  mc.task_priority, mc.task_pinned_core, M5.Mic.isRunning() ? 1 : 0);

    static const uint8_t regs[] = {0x00, 0x01, 0x02, 0x0D, 0x0E, 0x14, 0x17, 0x1C, 0xFD, 0xFE};
    Serial.print("[DIAG] ES8311(0x18):");
    for (uint8_t r : regs) {
        uint8_t val = 0xFF;
        bool ok = M5.In_I2C.readRegister(ES8311_I2C_ADDR, r, &val, 1, 100000);
        if (ok) Serial.printf(" %02X=%02X", r, val);
        else Serial.printf(" %02X=ERR", r);
    }
    Serial.println();

    portENTER_CRITICAL(&micStatMux);
    memcpy(latestSamplesCopy, micStats.lastSamples, sizeof(latestSamplesCopy));
    portEXIT_CRITICAL(&micStatMux);
    Serial.print("[DIAG] Last 16 raw PCM samples:");
    for (int i = 0; i < 16; i++) {
        Serial.printf(" %d", latestSamplesCopy[i]);
    }
    Serial.println();
}

static void printDebugHelp() {
    Serial.println(
        "[HELP] Commands:\n"
        "  ? / h : this help\n"
        "  v     : toggle verbose SR/VAD logs\n"
        "  m     : enable MultiNet internal decoder log (open_log)\n"
        "  p     : print AFE pipeline & active MultiNet commands\n"
        "  i     : dump Mic config, ES8311 I2C regs, and 16 raw PCM samples\n"
        "  o     : toggle Mic over_sampling (2 <-> 1) and restart mic\n"
        "  c     : cycle Mic input_channel (R -> L -> LR) and restart mic\n"
        "  + / - : mic gain x2 / /2 (1..32)\n"
        "  w     : enter command listening mode (push-to-talk)\n"
        "  s     : swap target (RoverC-Pro <-> BugC2)\n"
        "  f/b/l/r/d/q/x/a : test motion / stop / gripper"
    );
}

// ---------------------------------------------------------------------------------------
// Microphone -> ESP-SR audio pump
// ---------------------------------------------------------------------------------------
static void onMicBlock(void*, void* data, size_t length) {
    const int16_t* s = (const int16_t*)data;
    int32_t bMin = 32767, bMax = -32768, bPeak = 0;
    uint64_t bSumSq = 0;
    int64_t bSumVal = 0;
    uint32_t bClips = 0;
    bool allZero = true;

    for (size_t i = 0; i < length; i++) {
        int32_t v = s[i];
        if (v != 0) allZero = false;
        if (v < bMin) bMin = v;
        if (v > bMax) bMax = v;
        int32_t av = (v < 0) ? -v : v;
        if (av > bPeak) bPeak = av;
        if (av >= 32000) bClips++;
        bSumSq += (uint64_t)((int64_t)v * (int64_t)v);
        bSumVal += v;
    }

    portENTER_CRITICAL(&micStatMux);
    micStats.blocks++;
    if (bMin < micStats.minSample) micStats.minSample = bMin;
    if (bMax > micStats.maxSample) micStats.maxSample = bMax;
    if (bPeak > micStats.peak) micStats.peak = bPeak;
    micStats.sumSq += bSumSq;
    micStats.sumVal += bSumVal;
    micStats.clipCount += bClips;
    if (allZero) micStats.zeroBlocks++;
    size_t tail = (length >= 16) ? (length - 16) : 0;
    for (size_t i = 0; i < 16 && (tail + i) < length; i++) {
        micStats.lastSamples[i] = s[tail + i];
    }
    portEXIT_CRITICAL(&micStatMux);

    if (bPeak > micPeakHold) micPeakHold = bPeak;
    size_t bytes = length * sizeof(int16_t);
    if (xStreamBufferSend(micStream, data, bytes, 0) != bytes) {
        micOverflows = micOverflows + 1;
    }
    M5.Mic.record((int16_t*)data, length);
}

static bool micStart() {
    auto mc = M5.Mic.config();
    mc.sample_rate = SR_SAMPLE_RATE;
    mc.over_sampling = micOverSampling;
    mc.input_channel = micInputChannel;
    mc.magnification = micGain;
    mc.noise_filter_level = 0;
    mc.dma_buf_count = 16;
    mc.task_priority = 6;   // above the SR feed/detect tasks (prio 5)
    mc.task_pinned_core = 0;
    M5.Mic.config(mc);
    M5.Mic.setBufferReleaseCallback(nullptr, onMicBlock);
    if (!M5.Mic.begin()) return false;
    bool ok = M5.Mic.record(micBlocks[0], MIC_BLOCK_SAMPLES, SR_SAMPLE_RATE);
    ok &= M5.Mic.record(micBlocks[1], MIC_BLOCK_SAMPLES, SR_SAMPLE_RATE);
    return ok;
}

static void micRestart() {
    M5.Mic.setBufferReleaseCallback(nullptr, nullptr);
    M5.Mic.end();
    srDrainStream = true;
    bool ok = micStart();
    Serial.printf("[VOICE] Mic restarted (%s): gain=%u os=%u ch=%s\n",
                  ok ? "OK" : "ERR", micGain, micOverSampling, inputChanName(micInputChannel));
    dumpEs8311AndMicConfig();
}

// ---------------------------------------------------------------------------------------
// ESP-SR direct tasks & control
// ---------------------------------------------------------------------------------------
static void enterCommandMode() {
    if (!srReady) return;
    srListenStartMs = millis();
    srCommandMode = true;
    srRequestedMode = SR_REQ_CMD;
}

static void enterWakeMode() {
    if (!srReady) return;
    srCommandMode = false;
    srRequestedMode = SR_REQ_WAKE;
}

static void srFeedTask(void*) {
    const size_t needBytes = (size_t)afeFeedChunk * sizeof(int16_t);
    int16_t* audioBuf = (int16_t*)heap_caps_malloc((size_t)afeFeedChunk * (size_t)afeFeedCh * sizeof(int16_t),
                                                   MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!audioBuf) {
        Serial.println("[SR] FATAL: failed to alloc audioBuf");
        vTaskDelete(nullptr);
        return;
    }

    while (true) {
        if (srDrainStream) {
            srDrainStream = false;
            while (xStreamBufferReceive(micStream, audioBuf, needBytes, 0) > 0) {}
        }
        uint8_t* dst = (uint8_t*)audioBuf;
        size_t got = 0;
        while (got < needBytes) {
            size_t n = xStreamBufferReceive(micStream, dst + got, needBytes - got, pdMS_TO_TICKS(200));
            if (n == 0) {
                micUnderruns = micUnderruns + 1;
                break;
            }
            got += n;
        }
        if (got < needBytes) {
            memset(dst + got, 0, needBytes - got);
        }

        // Expand mono to feed channels if AFE expects > 1 channel
        if (afeFeedCh > 1) {
            for (int i = afeFeedChunk - 1; i >= 0; i--) {
                for (int c = afeFeedCh - 1; c >= 0; c--) {
                    audioBuf[i * afeFeedCh + c] = (c == 0) ? audioBuf[i] : 0;
                }
            }
        }

        afeHandle->feed(afeData, audioBuf);
        srFeedBlocks = srFeedBlocks + 1;
        vTaskDelay(1);
    }
}

static void srDetectTask(void*) {
    bool inCmdMode = false;
    int prevVad = -1;

    while (true) {
        int req = srRequestedMode;
        if (req != SR_REQ_NONE) {
            srRequestedMode = SR_REQ_NONE;
            if (req == SR_REQ_CMD && !inCmdMode) {
                afeHandle->disable_wakenet(afeData);
                multinet->clean(mnData);
                inCmdMode = true;
                srCommandMode = true;
                srListenStartMs = millis();
                if (verboseDebug) Serial.println("[SR] Mode -> COMMAND");
            } else if (req == SR_REQ_WAKE && inCmdMode) {
                afeHandle->enable_wakenet(afeData);
                inCmdMode = false;
                srCommandMode = false;
                if (verboseDebug) Serial.println("[SR] Mode -> WAKEWORD");
            } else if (req == SR_REQ_CMD && inCmdMode) {
                multinet->clean(mnData);
                srListenStartMs = millis();
            }
        }

        afe_fetch_result_t* res = afeHandle->fetch(afeData);
        if (!res || res->ret_value == ESP_FAIL) {
            vTaskDelay(10);
            continue;
        }

        srFetchCount = srFetchCount + 1;
        srLastVolDb = res->data_volume;
        if (res->data_volume > srMaxVolDb) srMaxVolDb = res->data_volume;
        srLastRbPct = res->ringbuff_free_pct;
        int vad = (int)res->vad_state;
        srLastVad = vad;

        if (verboseDebug && vad != prevVad) {
            if (prevVad != -1) {
                Serial.printf("[SR] VAD -> %s (vol=%.1f dBFS, rb=%.2f)\n",
                              vad == VAD_SPEECH ? "SPEECH" : "SILENCE",
                              res->data_volume, res->ringbuff_free_pct);
            }
            prevVad = vad;
        }

        if (!inCmdMode) {
            if (res->wakeup_state == WAKENET_DETECTED || res->wakeup_state == WAKENET_CHANNEL_VERIFIED) {
                if (verboseDebug) {
                    Serial.printf("[SR] WakeNet state=%d word=%d ch=%d vol=%.1f dBFS\n",
                                  (int)res->wakeup_state, res->wake_word_index,
                                  res->trigger_channel_id, res->data_volume);
                }
                afeHandle->disable_wakenet(afeData);
                multinet->clean(mnData);
                inCmdMode = true;
                srCommandMode = true;
                srListenStartMs = millis();
                SrEvt ev = {
                    (uint8_t)(res->wakeup_state == WAKENET_CHANNEL_VERIFIED ? EVT_WAKEWORD_CHANNEL : EVT_WAKEWORD),
                    (int16_t)res->trigger_channel_id,
                    (int16_t)res->wake_word_index,
                    ""
                };
                xQueueSend(srEvtQueue, &ev, 0);
            }
        } else {
            esp_mn_state_t mnState = multinet->detect(mnData, res->data);
            if (mnState == ESP_MN_STATE_DETECTED) {
                esp_mn_results_t* mnRes = multinet->get_results(mnData);
                if (verboseDebug && mnRes) {
                    Serial.printf("[SR] MN DETECTED num=%d str=\"%s\" raw=\"%s\"\n",
                                  mnRes->num, mnRes->string, mnRes->raw_string);
                    for (int i = 0; i < mnRes->num; i++) {
                        Serial.printf("     TOP %d: cmd=%d phrase=%d prob=%.3f\n",
                                      i + 1, mnRes->command_id[i], mnRes->phrase_id[i], mnRes->prob[i]);
                    }
                }
                int cmdId = (mnRes && mnRes->num > 0) ? mnRes->command_id[0] : -1;
                int phrId = (mnRes && mnRes->num > 0) ? mnRes->phrase_id[0] : -1;
                SrEvt ev = {EVT_COMMAND, (int16_t)cmdId, (int16_t)phrId, ""};
                if (mnRes) {
                    strlcpy(ev.text, mnRes->string, sizeof(ev.text));
                }
                multinet->clean(mnData);
                srListenStartMs = millis();
                xQueueSend(srEvtQueue, &ev, 0);
            } else if (mnState == ESP_MN_STATE_TIMEOUT) {
                esp_mn_results_t* mnRes = multinet->get_results(mnData);
                if (verboseDebug) {
                    Serial.printf("[SR] MN TIMEOUT num=%d str=\"%s\" raw=\"%s\"\n",
                                  mnRes ? mnRes->num : 0,
                                  mnRes ? mnRes->string : "",
                                  mnRes ? mnRes->raw_string : "");
                }
                if (alwaysListen) {
                    multinet->clean(mnData);
                    srListenStartMs = millis();
                    srCommandMode = true;
                } else {
                    afeHandle->enable_wakenet(afeData);
                    inCmdMode = false;
                    srCommandMode = false;
                    SrEvt ev = {EVT_TIMEOUT, -1, -1, ""};
                    xQueueSend(srEvtQueue, &ev, 0);
                }
            }
        }
    }
}

static bool srModelsPresent() {
    const esp_partition_t* p =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "model");
    if (!p) return false;
    uint32_t count = 0xFFFFFFFFU;
    if (esp_partition_read(p, 0, &count, sizeof(count)) != ESP_OK) return false;
    return count > 0 && count < 64; // srmodels.bin starts with its model count
}

// ---------------------------------------------------------------------------------------
// ESP-NOW (same protocol and peer learning as the Atom JoyStick)
// ---------------------------------------------------------------------------------------
static void queueAction(uint8_t flag) {
    actionId++;
    if (actionId == 0) actionId = 1;
    if (flag == RC_FLAG_ESTOP) pendingFlags = RC_FLAG_ESTOP;
    else pendingFlags |= flag;
    pendingRepeat = 3;
    Serial.printf("[VOICE] ACT id=%u flags=0x%02X tgt=%u\n", actionId, flag, activeTarget);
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

    portENTER_CRITICAL(&telemMux);
    memcpy(&rxTelemBuf, &pkt, sizeof(pkt));
    if (info && info->src_addr) memcpy(rxTelemMac, info->src_addr, 6);
    else memset(rxTelemMac, 0, 6);
    rxTelemSlot = slotOf(pkt.robot_id);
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
    Serial.printf("[VOICE] Robot peer %02X:%02X:%02X:%02X:%02X:%02X (%s)\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], lk.peerAdded ? "UNI" : "ERR");
}

static void processTelemetry(uint32_t nowMs) {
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
    if (gotSlot >= 2) return;

    RobotLink& lk = robotLinks[gotSlot];
    bool firstSeen = (lk.lastRxMs == 0);
    if (pktMac[0] | pktMac[1] | pktMac[2] | pktMac[3] | pktMac[4] | pktMac[5]) {
        ensureRobotPeer(lk, pktMac);
    }
    lk.prevTripped = (pkt.flags & RC_STAT_TRIPPED) != 0;
    memcpy(&lk.telem, &pkt, sizeof(pkt));
    lk.lastRxMs = nowMs;

    if (!autoPickedTarget && firstSeen && robotLinks[slotOf(activeTarget)].lastRxMs == 0) {
        activeTarget = pkt.robot_id;
        autoPickedTarget = true;
        Serial.printf("[VOICE] Auto-selected %s\n", targetName(activeTarget));
    }
}

// ---------------------------------------------------------------------------------------
// Motion sequences
// ---------------------------------------------------------------------------------------
static inline int8_t linSpeed() { return (int8_t)SPEED_LEVELS[speedIdx]; }
static inline int8_t rotSpeed() {
    return (int8_t)((activeTarget == RC_TARGET_BUGC2) ? ROT_BUGC[speedIdx] : ROT_ROVERC[speedIdx]);
}

static void clearSteps() {
    stepCount = 0;
    stepIdx = 0;
    stepStarted = false;
    turnSeenBusy = false;
    outX = outY = outZ = 0;
}

static void addStep(int8_t x, int8_t y, int8_t z, uint16_t ms, uint8_t flags = 0) {
    if (stepCount >= MAX_STEPS) return;
    steps[stepCount++] = {x, y, z, flags, ms, false};
}

static void addTurnStep(uint8_t turnFlags) {
    if (stepCount >= MAX_STEPS) return;
    steps[stepCount++] = {0, 0, 0, turnFlags, TURN_WAIT_TIMEOUT_MS, true};
}

static inline bool motionActive() { return stepIdx < stepCount; }

static void updateMotion(uint32_t nowMs) {
    if (robotOnline(activeTarget) && (robotLinks[slotOf(activeTarget)].telem.flags & RC_STAT_TRIPPED)) {
        clearSteps();
        return;
    }
    while (stepIdx < stepCount) {
        Step& s = steps[stepIdx];
        if (!stepStarted) {
            stepStarted = true;
            turnSeenBusy = false;
            stepStartMs = nowMs;
            stepEndMs = nowMs + s.ms;
            if (s.flags) queueAction(s.flags);
        }
        if (s.waitForTurn) {
            outX = outY = outZ = 0;
            const RobotLink& lk = robotLinks[slotOf(activeTarget)];
            if (lk.lastRxMs > stepStartMs) {
                if ((lk.telem.flags & RC_STAT_TURNING) != 0) {
                    turnSeenBusy = true;
                } else if (turnSeenBusy) {
                    stepIdx++;
                    stepStarted = false;
                    continue;
                }
            }
            if (!turnSeenBusy && (int32_t)(nowMs - stepStartMs) >= TURN_ACK_TIMEOUT_MS) {
                stepIdx++;
                stepStarted = false;
                continue;
            }
            if ((int32_t)(nowMs - stepEndMs) < 0) {
                return;
            }
            stepIdx++;
            stepStarted = false;
            continue;
        }
        if ((int32_t)(nowMs - stepEndMs) < 0) {
            outX = s.x; outY = s.y; outZ = s.z;
            return;
        }
        stepIdx++;
        stepStarted = false;
    }
    outX = outY = outZ = 0;
}

static void stopAll(bool estop) {
    clearSteps();
    if (estop) queueAction(RC_FLAG_ESTOP);
}

static void showHeard(const char* text, uint16_t color, const char* note = "") {
    strlcpy(lastHeard, text, sizeof(lastHeard));
    strlcpy(lastNote, note, sizeof(lastNote));
    lastHeardColor = color;
    lastHeardMs = millis();
}

static void handleVoiceCommand(int cmd) {
    if (cmd < 0 || cmd >= VC_COUNT) return;
    const int8_t v = linSpeed();
    const int8_t w = rotSpeed();
    const uint8_t slot = slotOf(activeTarget);
    const bool rover = (activeTarget == RC_TARGET_ROVERC);
    const RobotLink& lk = robotLinks[slot];
    const bool online = robotOnline(activeTarget);
    char note[32] = "";

    switch (cmd) {
        case VC_FORWARD:     clearSteps(); addStep(0,  v, 0, MOVE_MS[slot]); break;
        case VC_BACK:        clearSteps(); addStep(0, -v, 0, MOVE_MS[slot]); break;
        case VC_TURN_LEFT:   clearSteps(); addTurnStep(RC_FLAG_TURN_LEFT_90); break;
        case VC_TURN_RIGHT:  clearSteps(); addTurnStep(RC_FLAG_TURN_RIGHT_90); break;
        case VC_SLIDE_LEFT:  clearSteps(); addStep(-v, 0, 0, MOVE_MS[slot]); break;
        case VC_SLIDE_RIGHT: clearSteps(); addStep( v, 0, 0, MOVE_MS[slot]); break;
        case VC_TURN_AROUND: clearSteps(); addTurnStep(RC_FLAG_TURN_180); break;
        case VC_STOP:        stopAll(true); break;
        case VC_FASTER:
            if (speedIdx < 2) speedIdx++;
            snprintf(note, sizeof(note), "speed %u%%", SPEED_LEVELS[speedIdx]);
            break;
        case VC_SLOWER:
            if (speedIdx > 0) speedIdx--;
            snprintf(note, sizeof(note), "speed %u%%", SPEED_LEVELS[speedIdx]);
            break;
        case VC_OPEN_GRIP:
        case VC_CLOSE_GRIP: {
            if (!rover) { strlcpy(note, "BugC2 has no gripper", sizeof(note)); break; }
            bool isOpen = lk.telem.servo0 < 45;
            bool wantOpen = (cmd == VC_OPEN_GRIP);
            if (online && isOpen == wantOpen) {
                strlcpy(note, wantOpen ? "already open" : "already closed", sizeof(note));
            } else {
                queueAction(RC_FLAG_AUX_TOGGLE);
            }
            break;
        }
        case VC_LIGHTS:
            if (rover) strlcpy(note, "RoverC has no LEDs", sizeof(note));
            else queueAction(RC_FLAG_AUX_TOGGLE);
            break;
        case VC_HEADING_HOLD: queueAction(RC_FLAG_HH_TOGGLE); break;
        case VC_CALIBRATE:
            stopAll(false);
            queueAction(RC_FLAG_CAL_IMU);
            strlcpy(note, "keep robot still", sizeof(note));
            break;
        case VC_SELECT_ROVER:
        case VC_SELECT_BUG:
            stopAll(false);
            activeTarget = (cmd == VC_SELECT_ROVER) ? RC_TARGET_ROVERC : RC_TARGET_BUGC2;
            autoPickedTarget = true;
            break;
        case VC_PLAY: {
            clearSteps();
            const uint16_t wig = 220;
            addStep(0, 0,  w, wig, RC_FLAG_AUX_TOGGLE);
            addStep(0, 0, -w, wig);
            addStep(0, 0,  w, wig);
            addStep(0, 0, -w, wig);
            addStep(0,  v, 0, PLAY_HOP_MS[slot]);
            addStep(0, -v, 0, PLAY_HOP_MS[slot]);
            if (rover) {
                addStep( v, 0, 0, 300);
                addStep(-v, 0, 0, 300);
            }
            addStep(0, 0, 0, 150);
            addTurnStep(RC_FLAG_TURN_180);
            addTurnStep(RC_FLAG_TURN_180 | RC_FLAG_AUX_TOGGLE);
            break;
        }
        case VC_SQUARE:
            clearSteps();
            for (uint8_t i = 0; i < 4; i++) {
                addStep(0, v, 0, SQUARE_LEG_MS[slot]);
                addStep(0, 0, 0, 180);
                addTurnStep(RC_FLAG_TURN_RIGHT_90);
                addStep(0, 0, 0, 180);
            }
            break;
        default:
            break;
    }

    if (note[0] == 0 && !online && cmd != VC_SELECT_ROVER && cmd != VC_SELECT_BUG &&
        cmd != VC_FASTER && cmd != VC_SLOWER) {
        snprintf(note, sizeof(note), "%s offline", rover ? "RoverC" : "BugC2");
    }
    showHeard(VC_NAMES[cmd], cmd == VC_STOP ? TFT_RED : TFT_YELLOW, note);
}

static void sendCommandPacket() {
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

    const RobotLink& lk = robotLinks[slotOf(activeTarget)];
    const uint8_t* dst = (lk.hasMac && lk.peerAdded) ? lk.mac : RC_BROADCAST_MAC;
    esp_now_send(dst, (const uint8_t*)&cmd, sizeof(cmd));
}

// ---------------------------------------------------------------------------------------
// UI (240 x 135 landscape, full-frame sprite to avoid flicker)
// ---------------------------------------------------------------------------------------
static void drawUi() {
    auto& c = canvas;
    const int W = c.width();
    const uint32_t nowMs = millis();
    const RobotLink& lk = robotLinks[slotOf(activeTarget)];
    const bool online = robotOnline(activeTarget);
    const bool tripped = online && (lk.telem.flags & RC_STAT_TRIPPED);

    c.fillScreen(TFT_BLACK);
    c.setTextDatum(top_left);

    // Header
    uint16_t hdrBg = online ? (activeTarget == RC_TARGET_ROVERC ? 0x0265 : 0x2940) : 0x4000;
    c.fillRect(0, 0, W, 20, hdrBg);
    c.setFont(&fonts::Font2);
    c.setTextColor(TFT_WHITE, hdrBg);
    c.drawString(targetName(activeTarget), 4, 2);
    c.setTextDatum(top_right);
    char buf[48];
    if (stickBatPct >= 0) snprintf(buf, sizeof(buf), "%s  %d%%", online ? "ONLINE" : "OFFLINE", stickBatPct);
    else snprintf(buf, sizeof(buf), "%s", online ? "ONLINE" : "OFFLINE");
    c.drawString(buf, W - 4, 2);

    // Listening panel
    c.setTextDatum(middle_center);
    if (!srReady) {
        c.fillRect(0, 22, W, 34, TFT_RED);
        c.setTextColor(TFT_WHITE, TFT_RED);
        c.setFont(&fonts::Font2);
        c.drawString(srError ? srError : "Speech init failed", W / 2, 39);
    } else if (srCommandMode) {
        c.fillRect(0, 22, W, 34, 0x03E0);
        c.setTextColor(TFT_WHITE, 0x03E0);
        c.setFont(&fonts::FreeSansBold12pt7b);
        c.drawString(alwaysListen ? "ALWAYS ON" : "LISTENING", W / 2, 37);
        if (!alwaysListen) {
            uint32_t el = nowMs - srListenStartMs;
            int remain = (el >= LISTEN_WINDOW_MS) ? 0 : (int)((LISTEN_WINDOW_MS - el) * W / LISTEN_WINDOW_MS);
            c.fillRect(0, 52, remain, 4, TFT_WHITE);
        }
    } else {
        c.fillRect(0, 22, W, 34, 0x18E3);
        c.setTextColor(TFT_LIGHTGREY, 0x18E3);
        c.setFont(&fonts::FreeSans9pt7b);
        c.drawString("Say \"Hi ESP\" or press A", W / 2, 39);
    }

    // Last heard command
    if (lastHeard[0]) {
        bool fresh = (nowMs - lastHeardMs) < 4000;
        uint16_t col = (fresh || motionActive()) ? lastHeardColor : TFT_DARKGREY;
        c.setTextColor(col, TFT_BLACK);
        c.setFont(&fonts::FreeSansBold12pt7b);
        c.drawString(lastHeard, W / 2, 70);
        if (lastNote[0]) {
            c.setFont(&fonts::Font2);
            c.setTextColor(fresh ? TFT_ORANGE : TFT_DARKGREY, TFT_BLACK);
            c.drawString(lastNote, W / 2, 89);
        }
    }

    // Mic level meter (peak, linear) - red when clipping
    int32_t peak = micPeakHold;
    micPeakHold = (peak * 3) / 4; // decay
    int bar = (int)((int64_t)peak * (W - 8) / 32768);
    c.drawRect(3, 97, W - 6, 6, TFT_DARKGREY);
    c.fillRect(4, 98, bar, 4, peak > 30000 ? TFT_RED : (peak > 12000 ? TFT_YELLOW : TFT_GREEN));

    // Telemetry
    c.setTextDatum(top_left);
    c.setFont(&fonts::Font2);
    c.setTextColor(TFT_CYAN, TFT_BLACK);
    if (online) {
        int hdg = (int)lroundf(lk.telem.heading_10x / 10.0f);
        snprintf(buf, sizeof(buf), "Bat %d%%%s  H%3d  HH:%s  %u%%",
                 lk.telem.battery_pct, (lk.telem.flags & RC_STAT_CHARGING) ? "+" : "",
                 hdg, (lk.telem.flags & RC_STAT_HH_ON) ? "ON" : "OFF", SPEED_LEVELS[speedIdx]);
    } else {
        snprintf(buf, sizeof(buf), "Waiting for robot...   %u%%", SPEED_LEVELS[speedIdx]);
    }
    c.drawString(buf, 4, 104);

    // Footer / safety banner
    if (tripped) {
        c.fillRect(0, 120, W, 15, TFT_RED);
        c.setTextColor(TFT_WHITE, TFT_RED);
        c.setTextDatum(middle_center);
        c.drawString("SAFETY STOP - hold A to reset", W / 2, 127);
    } else {
        c.setFont(&fonts::Font0);
        c.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
        c.setTextDatum(middle_center);
        c.drawString("A:talk/stop  holdA:E-STOP  B:robot  holdB:always", W / 2, 128);
    }

    c.pushSprite(0, 0);
}

// ---------------------------------------------------------------------------------------
// Setup / loop
// ---------------------------------------------------------------------------------------
static bool startSpeech() {
    if (!srModelsPresent()) {
        srError = "No speech models - reflash";
        Serial.println("[VOICE] ERROR: 'model' partition empty. Upload with custom_sr_model_flash = yes");
        return false;
    }

    micStream = xStreamBufferCreate(MIC_STREAM_BYTES, 1);
    micBlocks[0] = (int16_t*)heap_caps_malloc(MIC_BLOCK_SAMPLES * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    micBlocks[1] = (int16_t*)heap_caps_malloc(MIC_BLOCK_SAMPLES * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!micStream || !micBlocks[0] || !micBlocks[1]) {
        srError = "Out of memory";
        return false;
    }

    // 1. Load models + AFE + MultiNet BEFORE starting mic capture so startup overflows = 0.
    srModels = esp_srmodel_init("model");
    if (!srModels) {
        srError = "srmodel_init failed";
        Serial.println("[SR] ERROR: esp_srmodel_init(\"model\") returned NULL");
        return false;
    }
    Serial.printf("[SR] Models loaded: num=%d\n", srModels->num);
    for (int i = 0; i < srModels->num; i++) {
        Serial.printf("[SR]   [%d] %s (%s)\n", i,
                      srModels->model_name[i] ? srModels->model_name[i] : "?",
                      srModels->model_info && srModels->model_info[i] ? srModels->model_info[i] : "");
    }

    afe_config_t* afeCfg = afe_config_init("M", srModels, AFE_TYPE_SR, AFE_MODE_LOW_COST);
    if (!afeCfg) {
        srError = "afe_config failed";
        Serial.println("[SR] ERROR: afe_config_init() returned NULL");
        return false;
    }
    Serial.printf("[SR] wakenet_model='%s'\n", afeCfg->wakenet_model_name ? afeCfg->wakenet_model_name : "NULL");
    afe_config_print(afeCfg);

    afeHandle = esp_afe_handle_from_config(afeCfg);
    afeData = afeHandle ? afeHandle->create_from_config(afeCfg) : nullptr;
    afe_config_free(afeCfg);
    if (!afeHandle || !afeData) {
        srError = "AFE create failed";
        Serial.println("[SR] ERROR: AFE create_from_config() failed");
        return false;
    }
    afeHandle->print_pipeline(afeData);

    afeFeedChunk = afeHandle->get_feed_chunksize(afeData);
    afeFeedCh = afeHandle->get_feed_channel_num(afeData);
    int afeFetchChunk = afeHandle->get_fetch_chunksize(afeData);

    char* mnName = esp_srmodel_filter(srModels, ESP_MN_PREFIX, ESP_MN_ENGLISH);
    if (!mnName) {
        srError = "No MultiNet EN";
        Serial.println("[SR] ERROR: esp_srmodel_filter(mn, en) returned NULL");
        return false;
    }
    multinet = esp_mn_handle_from_name(mnName);
    mnData = multinet ? multinet->create(mnName, LISTEN_WINDOW_MS) : nullptr;
    if (!multinet || !mnData) {
        srError = "MultiNet create failed";
        Serial.printf("[SR] ERROR: multinet->create(%s) failed\n", mnName);
        return false;
    }
    int muChunk = multinet->get_samp_chunksize(mnData);
    Serial.printf("[SR] mn='%s' feed_chunk=%d feed_ch=%d fetch_chunk=%d mu_chunk=%d\n",
                  mnName, afeFeedChunk, afeFeedCh, afeFetchChunk, muChunk);

    esp_mn_commands_alloc((esp_mn_iface_t*)multinet, mnData);
    size_t g2pOk = 0, g2pFail = 0;
    for (size_t i = 0; i < SR_COMMAND_COUNT; i++) {
        char* phonemes = flite_g2p(SR_COMMANDS[i].str, 1);
        if (!phonemes) {
            g2pFail++;
            Serial.printf("[SR] G2P FAIL cmd=%d \"%s\"\n", SR_COMMANDS[i].command_id, SR_COMMANDS[i].str);
            continue;
        }
        esp_err_t ae = esp_mn_commands_phoneme_add(SR_COMMANDS[i].command_id, SR_COMMANDS[i].str, phonemes);
        if (i < 3 || ae != ESP_OK) {
            Serial.printf("[SR] G2P [%u] cmd=%d \"%s\" -> \"%s\" (%s)\n",
                          (unsigned)i, SR_COMMANDS[i].command_id, SR_COMMANDS[i].str, phonemes,
                          ae == ESP_OK ? "OK" : "ERR");
        }
        if (ae == ESP_OK) g2pOk++;
        else g2pFail++;
        free(phonemes);
    }
    esp_mn_error_t* errIds = esp_mn_commands_update();
    Serial.printf("[SR] Registered %u/%u phrases (fail=%u), update_errs=%d\n",
                  (unsigned)g2pOk, (unsigned)SR_COMMAND_COUNT, (unsigned)g2pFail,
                  errIds ? errIds->num : 0);
    if (errIds) {
        for (int i = 0; i < errIds->num; i++) {
            Serial.printf("[SR]   update err cmd=%d str=\"%s\"\n",
                          errIds->phrases[i]->command_id,
                          errIds->phrases[i]->string ? errIds->phrases[i]->string : "");
        }
    }

    // 2. Start mic and drain stream right before launching feed/detect tasks.
    if (!micStart()) {
        srError = "Microphone failed";
        Serial.println("[VOICE] ERROR: M5.Mic.begin() failed");
        return false;
    }
    dumpEs8311AndMicConfig();

    xStreamBufferReset(micStream);
    micOverflows = 0;
    BaseType_t t1 = xTaskCreatePinnedToCore(srFeedTask, "SR Feed", 4 * 1024, nullptr, 5, &srFeedTaskHandle, 0);
    BaseType_t t2 = xTaskCreatePinnedToCore(srDetectTask, "SR Detect", 8 * 1024, nullptr, 5, &srDetectTaskHandle, 1);
    if (t1 != pdPASS || t2 != pdPASS) {
        srError = "SR task create failed";
        Serial.println("[SR] ERROR: xTaskCreatePinnedToCore failed");
        return false;
    }

    Serial.printf("[VOICE] ESP-SR ready: %u phrases, wake word \"Hi ESP\" (verbose=%d)\n",
                  (unsigned)g2pOk, verboseDebug ? 1 : 0);
    return true;
}

static void startEspNow() {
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
        Serial.printf("[VOICE] ESP-NOW started on ch=%u\n", RC_WIFI_CHANNEL);
    } else {
        Serial.println("[VOICE] ESP-NOW init failed!");
    }
}

void setup() {
    auto cfg = M5.config();
    cfg.internal_imu = false;
    cfg.internal_spk = false; // speaker shares the ES8311 I2S bus with the mic
    cfg.internal_mic = true;
    M5.begin(cfg);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);

    M5.Display.setRotation(1);
    M5.Display.setBrightness(128);
    canvas.setColorDepth(16);
    canvas.setPsram(true);
    canvas.createSprite(M5.Display.width(), M5.Display.height());
    M5.BtnA.setHoldThresh(800);
    M5.BtnB.setHoldThresh(800);

    canvas.fillScreen(TFT_BLACK);
    canvas.setTextDatum(middle_center);
    canvas.setFont(&fonts::FreeSans9pt7b);
    canvas.setTextColor(TFT_WHITE);
    canvas.drawString("Loading speech models...", canvas.width() / 2, canvas.height() / 2);
    canvas.pushSprite(0, 0);

    srEvtQueue = xQueueCreate(8, sizeof(SrEvt));
    startEspNow();
    srReady = startSpeech();
    stickBatPct = M5.Power.getBatteryLevel();
    Serial.printf("[VOICE] board=%d psram=%u free_internal=%u\n", (int)M5.getBoard(),
                  (unsigned)ESP.getPsramSize(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    printDebugHelp();
    drawUi();
}

void loop() {
    M5.update();
    const uint32_t nowMs = millis();
    static uint32_t lastSendMs = 0, lastDrawMs = 0, lastBatMs = 0, lastLogMs = 0;

    processTelemetry(nowMs);

    // Speech events
    SrEvt e;
    while (srEvtQueue && xQueueReceive(srEvtQueue, &e, 0) == pdTRUE) {
        switch (e.event) {
            case EVT_WAKEWORD:
            case EVT_WAKEWORD_CHANNEL:
                Serial.printf("[VOICE] Wake word! (ch=%d word=%d)\n", e.command, e.phrase);
                break;
            case EVT_TIMEOUT:
                Serial.println("[VOICE] Listen timeout");
                break;
            case EVT_COMMAND:
                Serial.printf("[VOICE] Heard cmd=%d (%s) phrase=%d \"%s\"\n", e.command,
                              (e.command >= 0 && e.command < VC_COUNT) ? VC_NAMES[e.command] : "?",
                              e.phrase, e.text);
                handleVoiceCommand(e.command);
                break;
            default:
                break;
        }
    }

    // Buttons
    if (M5.BtnA.wasHold()) {
        stopAll(true);
        showHeard("E-STOP", TFT_RED, "safety trip cleared");
    } else if (M5.BtnA.wasClicked()) {
        if (motionActive()) {
            stopAll(true);
            showHeard("STOP", TFT_RED, "button");
        } else {
            enterCommandMode();
        }
    }
    if (M5.BtnB.wasHold()) {
        alwaysListen = !alwaysListen;
        if (alwaysListen) {
            enterCommandMode();
        } else {
            enterWakeMode();
        }
        showHeard(alwaysListen ? "ALWAYS LISTEN" : "WAKE WORD", TFT_CYAN,
                  alwaysListen ? "no \"Hi ESP\" needed" : "say \"Hi ESP\" first");
    } else if (M5.BtnB.wasClicked()) {
        stopAll(false);
        activeTarget = (activeTarget == RC_TARGET_ROVERC) ? RC_TARGET_BUGC2 : RC_TARGET_ROVERC;
        autoPickedTarget = true;
        showHeard(targetName(activeTarget), TFT_CYAN, "selected");
    }

    // Serial helpers (test & live audio debug)
    while (Serial.available()) {
        int ch = Serial.read();
        switch (ch) {
            case '?': case 'h': case 'H': printDebugHelp(); break;
            case 'v': case 'V':
                verboseDebug = !verboseDebug;
                Serial.printf("[VOICE] verboseDebug = %s\n", verboseDebug ? "ON" : "OFF");
                break;
            case 'm': case 'M':
                if (multinet && mnData) {
                    multinet->open_log(mnData);
                    Serial.println("[SR] Enabled MultiNet internal open_log()");
                }
                break;
            case 'p': case 'P':
                if (afeHandle && afeData) afeHandle->print_pipeline(afeData);
                if (multinet && mnData) esp_mn_active_commands_print();
                break;
            case 'i': case 'I':
                dumpEs8311AndMicConfig();
                break;
            case 'o': case 'O':
                micOverSampling = (micOverSampling == 2) ? 1 : 2;
                micRestart();
                break;
            case 'c': case 'C':
                if (micInputChannel == m5::input_channel_t::input_only_right)
                    micInputChannel = m5::input_channel_t::input_only_left;
                else if (micInputChannel == m5::input_channel_t::input_only_left)
                    micInputChannel = m5::input_channel_t::input_stereo;
                else
                    micInputChannel = m5::input_channel_t::input_only_right;
                micRestart();
                break;
            case 'f': handleVoiceCommand(VC_FORWARD); break;
            case 'b': handleVoiceCommand(VC_BACK); break;
            case 'l': handleVoiceCommand(VC_TURN_LEFT); break;
            case 'r': handleVoiceCommand(VC_TURN_RIGHT); break;
            case 'd': handleVoiceCommand(VC_PLAY); break;
            case 'q': handleVoiceCommand(VC_SQUARE); break;
            case 'x': case 'e': handleVoiceCommand(VC_STOP); break;
            case 'a': handleVoiceCommand(VC_OPEN_GRIP); break;
            case 'w': enterCommandMode(); Serial.println("[VOICE] Listening..."); break;
            case 's':
                activeTarget = (activeTarget == RC_TARGET_ROVERC) ? RC_TARGET_BUGC2 : RC_TARGET_ROVERC;
                autoPickedTarget = true;
                Serial.printf("[VOICE] Target %s\n", targetName(activeTarget));
                break;
            case '+':
                if (micGain < 32) {
                    micGain *= 2;
                    micRestart();
                }
                break;
            case '-':
                if (micGain > 1) {
                    micGain /= 2;
                    micRestart();
                }
                break;
            default: break;
        }
    }

    // 50 Hz command stream
    if (nowMs - lastSendMs >= 20) {
        lastSendMs = nowMs;
        updateMotion(nowMs);
        sendCommandPacket();
    }

    if (nowMs - lastDrawMs >= 66) {
        lastDrawMs = nowMs;
        drawUi();
    }

    if (nowMs - lastBatMs >= 5000) {
        lastBatMs = nowMs;
        stickBatPct = M5.Power.getBatteryLevel();
    }

    if (nowMs - lastLogMs >= 2000) {
        uint32_t dtMs = nowMs - lastLogMs;
        lastLogMs = nowMs;

        MicStats st;
        portENTER_CRITICAL(&micStatMux);
        st = micStats;
        micStats.blocks = 0;
        micStats.minSample = 32767;
        micStats.maxSample = -32768;
        micStats.peak = 0;
        micStats.sumSq = 0;
        micStats.sumVal = 0;
        micStats.clipCount = 0;
        micStats.zeroBlocks = 0;
        portEXIT_CRITICAL(&micStatMux);

        float maxVol = srMaxVolDb;
        srMaxVolDb = -100.0f;
        uint32_t fetchDelta = srFetchCount;
        srFetchCount = 0;

        if (Serial) {
            uint64_t totalSamples = (uint64_t)st.blocks * MIC_BLOCK_SAMPLES;
            uint32_t hz = (dtMs > 0) ? (uint32_t)(totalSamples * 1000ULL / dtMs) : 0;
            uint32_t rms = (totalSamples > 0) ? (uint32_t)sqrt((double)st.sumSq / (double)totalSamples) : 0;
            float dbfs = (rms > 0) ? (20.0f * log10f((float)rms / 32768.0f)) : -96.0f;
            int32_t dc = (totalSamples > 0) ? (int32_t)(st.sumVal / (int64_t)totalSamples) : 0;
            int32_t peak = (st.blocks > 0) ? st.peak : 0;

            const RobotLink& lk = robotLinks[slotOf(activeTarget)];
            Serial.printf("[VOICE] sr=%s mode=%s%s tgt=%s(%s,%s) tx=%u/%u "
                          "hz=%u rms=%u dbfs=%.1f peak=%ld dc=%ld clip=%lu zblk=%lu "
                          "afe_vol=%.1f/%.1f vad=%d rb=%.2f fetch=%lu ovf=%lu und=%lu gain=%u os=%u ch=%s\n",
                          srReady ? "OK" : "ERR", srCommandMode ? "CMD" : "WAKE", alwaysListen ? "+ALWAYS" : "",
                          targetName(activeTarget), robotOnline(activeTarget) ? "ON" : "OFF",
                          (lk.hasMac && lk.peerAdded) ? "UNI" : "BC", txOkCount, txFailCount,
                          (unsigned)hz, (unsigned)rms, dbfs, (long)peak, (long)dc,
                          (unsigned long)st.clipCount, (unsigned long)st.zeroBlocks,
                          srLastVolDb, maxVol, srLastVad, srLastRbPct, (unsigned long)fetchDelta,
                          (unsigned long)micOverflows, (unsigned long)micUnderruns,
                          micGain, micOverSampling, inputChanName(micInputChannel));
        }
        txOkCount = 0;
        txFailCount = 0;
    }
}
