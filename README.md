# m5-mini-rovers

Unified PlatformIO monorepo for the **M5Stack RoverC-Pro**, **M5Stack BugC2**, **M5Stack Atom JoyStick (AtomS3)**, and **M5Stack StickS3** offline voice ESP-NOW controller, including both the ESP32 host/controller firmware and the custom STM32F030 base firmware with a 2 KB I2C IAP bootloader.

## Repository Layout

| Path | Target | Summary |
| :--- | :--- | :--- |
| [`esp32/`](esp32/README.md) | **M5StickC (`roverc-pro`, `bugc2`), AtomS3 (`atom-joystick`) & StickS3 (`sticks3-voice`)** | Robot Web UI, IMU Heading Hold & tilt/impact safety, ESP-NOW 50 Hz RC link, STM32 I2C OTA flasher, Atom JoyStick firmware, and StickS3 offline ESP-SR voice controller |
| [`stm32/`](stm32/README.md) | **STM32F030F4P6 (BugC2) & STM32F030C8T6 (RoverC-Pro)** | Custom `0xA3` base firmware (deadband, slew limiting, V-comp, active brake, smoothed 12-bit ADC, servo auto-detach) + 2 KB `0xB0` I2C IAP bootloader |

## Quick Start

### 1. Build STM32 Bootloaders & OTA Images (`stm32/`)

Building `*_app` automatically stamps `AppMeta_t` + CRC-32, packages combined SWD images into `stm32/dist/`, and exports the bundled C headers directly into `esp32/src/bundled_stm32_*.h`:

```powershell
pio run -d stm32 -e bugc2_bl -e roverc_pro_bl -e bugc2_app -e roverc_pro_app
```

For initial one-time SWD flashing of the bootloader + app (`stm32/dist/*_combined.hex`) via J-Link EDU Mini or FLIRC Jeff Probe, see [`stm32/README.md`](stm32/README.md).

### 2. Build & Upload ESP32 Firmware (`esp32/`)

```powershell
# Build the default three ESP32 environments
pio run -d esp32

# Build StickS3 Voice (separate from default_envs; flashes srmodels.bin too)
pio run -d esp32 -e sticks3-voice

# Upload to hardware (example COM ports)
pio run -d esp32 -e roverc-pro -t upload --upload-port COM3
pio run -d esp32 -e bugc2 -t upload --upload-port COM5
pio run -d esp32 -e atom-joystick -t upload --upload-port COM9
pio run -d esp32 -e sticks3-voice -t upload --upload-port COM7
```

Once the 2 KB STM32 bootloader is installed, future STM32 firmware updates can be flashed over I2C directly from each robot's Web UI (`http://192.168.4.1`) or via `'f'` over `115200`-baud serial. See [`esp32/README.md`](esp32/README.md) for Atom JoyStick controls, Web UI details, and serial commands.
