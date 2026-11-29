# M5Stack RoverC-Pro, BugC2, Atom JoyStick & StickS3 Voice

PlatformIO firmware for two M5StickC-powered M5Stack robots (**RoverC-Pro** and **BugC2**), the **M5Stack Atom JoyStick (AtomS3)** ESP-NOW handheld controller, and the **M5Stack StickS3** offline voice controller.

---

## Build Environments (`platformio.ini`)

| Environment | Hardware | Role | Wi-Fi AP / Channel |
| :--- | :--- | :--- | :--- |
| `roverc-pro` | M5StickC (`m5stick-c`) + RoverC-Pro (`M5-RoverC`) | 4WD mecanum rover + servo gripper | `RoverC-Pro` / `rover1234` @ `192.168.4.1`, Ch `1` |
| `bugc2` | M5StickC (`m5stick-c`) + BugC2 (`M5Hat-BugC`) | 4WD micro-rover + dual RGB LEDs | `BugC2` / `bugc1234` @ `192.168.4.1`, Ch `1` |
| `atom-joystick` | M5Stack AtomS3 (`m5stack-atoms3`) + JoyStick Base | Dual-Hall-stick ESP-NOW RC controller | ESP-NOW on Ch `1` |
| `sticks3-voice` | M5Stack StickS3 (`boards/m5stack-sticks3.json`) | Offline **voice** ESP-NOW RC controller (ESP-SR) | ESP-NOW on Ch `1` |

### Build & Upload Commands

```powershell
# Build default environments (roverc-pro, bugc2, atom-joystick)
pio run

# Build StickS3 Voice (not in default_envs)
pio run -e sticks3-voice

# Upload specific targets (example COM ports)
pio run -e roverc-pro -t upload --upload-port COM3
pio run -e bugc2 -t upload --upload-port COM5
pio run -e atom-joystick -t upload --upload-port COM9
pio run -e sticks3-voice -t upload --upload-port COM7
```

---

## Atom JoyStick (AtomS3) Controller

Source: [`src/joystick_main.cpp`](src/joystick_main.cpp), [`src/rc_protocol.h`](src/rc_protocol.h)

### Hardware Notes

- **MCU:** M5Stack AtomS3 (`ESP32-S3`, 128×128 LCD, screen button `BtnA` on `GPIO 41`, native USB-CDC at `115200` baud).
- **Base Co-Processor:** STM32F030F4P6 at `I2C 0x59` (`SDA = GPIO 38`, `SCL = GPIO 39`, `400 kHz`), passive buzzer on `GPIO 5`.
- **Registers Used:**
  - Left Stick: `0x00` (`LX`), `0x02` (`LY`)
  - Right Stick: `0x20` (`RX`), `0x22` (`RY`)
  - Dual Battery Voltages: `0x60` (`BAT_1`), `0x62` (`BAT_2`, read in mV and converted via `mV / 1000.0f`)
  - Base Buttons (active-low): `0x70`..`0x73`
  - Firmware Version: `0xFE`
- **USB-C Ports & Power Switch:**
  - Use the **AtomS3 USB-C port** for flashing and serial monitoring (`upload_speed = 460800`, `-DARDUINO_USB_CDC_ON_BOOT=1`).
  - Use the **base USB-C port** to charge the base batteries.
  - **The base power switch must be ON** to read battery voltages from `0x60`/`0x62`; when powered only via the AtomS3 USB-C with the base switch off, battery readings report ~`0.14–0.18 V`.

### Controls

| Input | Action | Notes |
| :--- | :--- | :--- |
| **Left Stick (X / Y)** | Strafe Left/Right (`X`) & Forward/Reverse (`Y`) | Hall scaling (`deadband = 130`, `fullSpan = 1600`, `expo = 0.35`), auto-calibrated at boot |
| **Right Stick (X)** | Rotate / Spin CW/CCW (`Z`) | `expo = 0.65`; per-tier yaw caps: `{18, 42, 75}` (RoverC-Pro) or `{14, 22, 32}` (BugC2) |
| **Screen Button (`BtnA`) — Short Press** | Swap active robot (`RoverC-Pro` ↔ `BugC2`) | Also auto-selects the first robot seen on telemetry at boot |
| **Screen Button (`BtnA`) — Long Press (≥ 0.8 s)** | Recalibrate stick centers | Plays `2.4 kHz` confirmation beep; keep sticks centered |
| **Left Shoulder (`0x70`)** | Cycle speed cap: **`20%` → `50%` → `90%`** | Defaults to `50%` at boot |
| **Right Shoulder (`0x71`)** | Toggle Aux feature on active robot | **RoverC-Pro:** Gripper Open/Close (`10°`/`90°`); **BugC2:** cycle RGB LED preset |
| **Left Stick Click (`0x72`) — Short Press** | Toggle **Heading Hold** | Plays `1.8 kHz` beep |
| **Left Stick Click (`0x72`) — Long Press (≥ 0.8 s)** | Zero / Calibrate active robot **IMU** | Sends `RC_FLAG_CAL_IMU` + `2.4 kHz` beep — **keep robot still ~0.5 s** |
| **Right Stick Click (`0x73`)** | **E-STOP** & clear Tilt/Impact safety trip | Plays `1.0 kHz` beep |

### ESP-NOW Protocol & Latency Design

- Both robots run `WIFI_AP_STA` on **Channel 1** (`RC_WIFI_CHANNEL = 1`) with Wi-Fi power saving disabled (`WiFi.setSleep(false)` and `esp_wifi_set_ps(WIFI_PS_NONE)`).
- Commands (`RcCmdPacket`, CRC-16/CCITT-FALSE) transmit at **50 Hz**; telemetry (`RcTelemPacket`) returns at **4 Hz**.
- **Unicast Peer Learning:** Broadcast (`FF:FF:FF:FF:FF:FF`) is used only for initial discovery and 1 Hz telemetry fallback; once a robot responds, the controller switches to direct unicast for low-latency delivery (`maxGap ~32–37 ms`, zero drops in steady state).
- **Button Reliability & Watchdog:** Edge actions use `action_id` deduplication with 3-frame repeat; robots stop motors automatically after a **600 ms** command timeout.
- **USB-CDC Non-Blocking Logging:** `Serial.setTxTimeoutMs(0)` and `if (Serial)` prevent ESP32-S3 USB-CDC `Serial.printf` stalls when no serial monitor is attached.
- **LCD Rendering:** Dirty-region redraw updates only changed UI tiles.

---

## StickS3 Voice Controller

Source: [`src/voice_main.cpp`](src/voice_main.cpp) · not in `default_envs`, build it explicitly:

```powershell
pio run -e sticks3-voice -t upload --upload-port COM7
pio device monitor -e sticks3-voice
```

### How it works

- **Fully offline** speech recognition using the direct Espressif **ESP-SR** AFE + WakeNet9 (**"Hi ESP"**) + MultiNet7 (English) API bundled with Arduino-ESP32 3.x (phonemes generated on-device via `flite_g2p`; edit `SR_COMMANDS[]` to add phrases).
- **Audio Pipeline:** ES8311 mic via `M5Unified` `Mic_Class` (`16 kHz` mono, right channel by default) → FreeRTOS stream buffer (`micStream`) → `srFeedTask` (`afeHandle->feed`) → `srDetectTask` (`afeHandle->fetch` + WakeNet9 / `multinet->detect`). The speaker is disabled because it shares the ES8311 I2S bus with the mic.
- Recognised commands become timed linear moves or **closed-loop IMU turns** sent over the `50 Hz` `RcCmdPacket` protocol with unicast peer learning and telemetry (requires the updated robot firmware for `RC_FLAG_TURN_*` / `RC_STAT_TURNING`; the robot's `600 ms` drive watchdog still applies).
- **Speech models:** [`scripts/sticks3_sr_model.py`](scripts/sticks3_sr_model.py) flashes `srmodels.bin` (~3.3 MB) into the `model` partition of [`partitions_sticks3_sr.csv`](partitions_sticks3_sr.csv) on each upload (`custom_sr_model_flash = yes` by default). After the first successful upload you can set `custom_sr_model_flash = no` in `platformio.ini` to speed up subsequent uploads. If the screen shows *"No speech models - reflash"*, set it back to `yes` and upload again.

### Voice commands

Say **"Hi ESP"** (or press **BtnA**), then speak commands. The listening window (`~5.8 s`, green bar) restarts after every recognised command, so you can chain commands.

| Command | Example phrases | Action |
| :--- | :--- | :--- |
| Forward / Back | "go forward", "move back", "reverse" | Drive (`1.0 s` RoverC / `0.5 s` BugC2) |
| Turn | "turn left", "rotate right" | Closed-loop IMU `90°` turn (`RC_FLAG_TURN_LEFT_90` / `RC_FLAG_TURN_RIGHT_90`) |
| Slide | "slide left", "go right" | Strafe (`1.0 s` RoverC / `0.5 s` BugC2) |
| Turn around | "turn around", "spin around" | Closed-loop IMU `180°` turn (`RC_FLAG_TURN_180`) |
| **Stop** | "stop", "halt", "freeze", "emergency stop" | Cancel move + `RC_FLAG_ESTOP` |
| Speed | "faster", "slow down" | `30%` → `50%` → `80%` |
| Gripper | "open gripper", "close claw", "grab it" | RoverC-Pro gripper (uses telemetry to skip if already there) |
| Lights | "change lights", "next color" | BugC2 LED preset |
| Heading hold | "heading hold", "toggle heading hold" | Toggle |
| Calibrate | "calibrate compass", "reset heading" | Zero robot IMU (keep still) |
| Select robot | "select rover", "switch to bug" | Change target |
| Fun | "play", "drive a square" | Wiggles + closed-loop IMU `90°` / `360°` turn sequences |

Turns (`turn left`, `turn right`, `turn around`, `drive a square`, and `play`'s spin) trigger the robot's closed-loop IMU turn controller over ESP-NOW and wait on the `RC_STAT_TURNING` telemetry handshake (requires updated robot firmware). Adjust `MOVE_MS[]`, `SQUARE_LEG_MS[]`, and `PLAY_HOP_MS[]` at the top of [`src/voice_main.cpp`](src/voice_main.cpp) per robot.

### Buttons

| Input | Action |
| :--- | :--- |
| **BtnA click** | Push-to-talk (skip wake word), or **stop** if a move is running |
| **BtnA hold (`0.8 s`)** | E-STOP + clear robot safety trip |
| **BtnB click** | Swap robot (`RoverC-Pro` ↔ `BugC2`) |
| **BtnB hold (`0.8 s`)** | Toggle **ALWAYS LISTEN** (no wake word; more false triggers) |

### Serial (`115200` baud)

- `?` / `h` — Print help
- `v` — Toggle verbose SR/VAD logs
- `m` — Enable MultiNet internal decoder log (`open_log`)
- `p` — Print AFE pipeline & active MultiNet commands
- `i` — Dump `M5.Mic` config, ES8311 (`0x18`) I2C registers, and 16 raw PCM samples
- `o` — Toggle mic `over_sampling` (`2` ↔ `1`) and restart mic
- `c` — Cycle mic `input_channel` (`R` → `L` → `LR`) and restart mic
- `+` / `-` — Adjust mic gain ×2 / ÷2 (`1..32`; watch the level bar: red indicates clipping)
- `w` — Enter command listening mode (push-to-talk)
- `s` — Swap active target (`RoverC-Pro` ↔ `BugC2`)
- `f` / `b` / `l` / `r` / `d` / `q` / `x` / `a` — Test motion / play / square / stop / gripper

---

## Robot Features & Web UI (`src/main.cpp`, `src/web_ui.h`, `src/stm32_ota.h`)

- **Web Control UI (`http://192.168.4.1`):**
  - 3 drive modes, live IMU compass & precision turns, Heading Hold toggle, Tilt/Impact safety latch + reset.
  - Servo gripper control (RoverC-Pro) and RGB LED presets (BugC2).
  - **STM32 `0xA3` Tuning** card for base motor controller tuning.
  - **STM32 I2C Bootloader OTA** card to flash bundled STM32 application images (`src/bundled_stm32_bugc2.h`, `src/bundled_stm32_roverc.h`) over I2C (`0x38` / `0xB0`).
  - **RoverC Charge Boost (opt-in):** toggles AXP192 charge current between `100 mA` and `280 mA`.

---

## Serial Commands (`115200` baud)

### Atom JoyStick
- `s` — Swap active robot target (`RoverC-Pro` ↔ `BugC2`)
- `a` — Toggle Aux feature (Gripper / LED preset)
- `i` — Zero / Calibrate active robot IMU
- `e` — E-STOP / clear safety trip
- Periodic `[JOY]` log (every 2 s): prints `b1`/`b2` voltages, `UNI`/`BC` link mode, `txOk/txFail`, `loop`/`i2c`/`draw` timings, `xyz` command, and robot battery (`r_bat`).

### Robots (`RoverC-Pro` / `BugC2`)
- `p` — Scan I2C bus and dump STM32 `0x38` registers
- `f` — Flash bundled STM32 firmware over I2C OTA
- `b` — Command STM32 into `0xB0` I2C bootloader
- `c` — Toggle RoverC AXP192 Charge Boost (`100 mA` ↔ `280 mA`)
