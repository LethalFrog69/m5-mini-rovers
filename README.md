# BugC2 / RoverC-Pro Custom STM32F030F4P6 Firmware

Modular PlatformIO (`stm32cube`) firmware for the M5Stack **BugC2** and **RoverC-Pro** STM32 co-processors, featuring a two-stage smoothed battery ADC driver, live I2C-tunable motor conditioning (deadband, slew-rate limiting, voltage feed-forward), active short-braking, and build profiles for **SEGGER J-Link EDU Mini**, **FLIRC Jeff Probe**, and **I2C IAP Bootloader chaining**.

## Reference Documentation & Schematics (For Antigravity)

Download the schematic PDFs from the **Schematic** section on each official M5Stack documentation page below before modifying `include/board_pins.h`:

| Target Hardware | Official Documentation & Schematic Source | Reference Firmware / Host Repo |
| :--- | :--- | :--- |
| **M5Stack BugC2** | https://docs.m5stack.com/en/app/BugC2 | https://github.com/m5stack/M5Hat-BugC-Internal-FW<br>https://github.com/m5stack/M5Hat-BugC |
| **M5Stack RoverC-Pro** | https://docs.m5stack.com/en/hat/RoverC-Pro | https://github.com/m5stack/M5-RoverC |

### Antigravity Setup Prompt
> Fetch the **BugC2** and **RoverC-Pro** schematic PDFs linked under the *Schematic* section of `https://docs.m5stack.com/en/app/BugC2` and `https://docs.m5stack.com/en/hat/RoverC-Pro`, save them into `docs/`, and update `MOTOR_PINS` and `BAT_ADC_*` in `include/board_pins.h` to match the STM32F030 pinout.

## Architecture & Signal-Conditioning Pipeline

```text
+-------------------------------------------------------------------------+
|                        M5StickC Plus2 (ESP32 Host)                      |
|                     I2C Master @ 400 kHz (SDA=G0, SCL=G26)              |
+------------------------------------+------------------------------------+
                                     |  I2C Address 0x38
                                     v
+-------------------------------------------------------------------------+
|                    STM32F030F4P6 Co-Processor (48 MHz)                  |
|                                                                         |
|  [battery_adc.c] (8x Burst + EMA Filter [0x09]) ---> Reg 0x20..0x21     |
|                                 |                                       |
|  [i2c_slave.c (IRQ)] ---> [registers.c] (target_speed, tuning params)   |
|                                 |                                       |
|                                 v  (10 ms Conditioning Pipeline)        |
|  +-------------------------------------------------------------------+  |
|  | 1. Deadband Remap [0x05] -> 2. Slew Ramp [0x06] -> 3. V-Comp [0x07]|  |
|  +---------------------------------+---------------------------------+  |
|                                    | applied_speed (Reg 0x30..0x33)     |
|                                    v                                    |
|  [motor_pwm.c (TIM14 IRQ)] ---> 8x GPIO (BSRR) ---> 4x L9110S H-Bridges |
+-------------------------------------------------------------------------+
```

## I2C Register Map (`0x38`)

| Register | Access | Default | Description |
| :--- | :--- | :--- | :--- |
| `0x00`–`0x03` | R/W | `0` | Target motor 0–3 speed (`int8_t`, `-100` to `+100`) |
| `0x04` | R/W | `0` | Brake mode (`0` = Coast, `1` = Active Short-Brake) |
| `0x05` | R/W | `0` | Deadband floor (`0`–`60`% duty applied at `|speed| = 1`) |
| `0x06` | R/W | `100` | Slew-rate limit (max `%` duty step per `10 ms`; `100` = instant) |
| `0x07` | R/W | `0` | Battery voltage feed-forward enable (`0` = Off, `1` = On) |
| `0x08` | R/W | `74` | Nominal battery voltage target (`V * 20`, e.g., `74` = `3.70 V`) |
| `0x09` | R/W | `4` | Battery ADC EMA filter shift (`1`–`7`; `4` -> ~160 ms tau) |
| `0x10`–`0x13` | W | — | RGB LED 4-byte burst `[idx, R, G, B]` |
| `0x20` | R | `0` | Smoothed battery 8-bit ADC (`adc12 >> 4`) |
| `0x30`–`0x31` | R | `0` | Smoothed battery 12-bit ADC (`LSB`, `MSB`) |
| `0x40`–`0x43` | R | `0` | Applied post-curve motor 0–3 speed (`int8_t`, `-100` to `+100`) |
| `0xFE` | R | `0xA3` | Custom firmware signature |

## Build & Flash Profiles (`platformio.ini`)

1. **`bugc2_jlink` (Default):** Flashes full 16 KB at `0x08000000` via **SEGGER J-Link EDU Mini**.
2. **`bugc2_jeff_probe`:** Flashes full 16 KB at `0x08000000` via **FLIRC Jeff Probe** (Black Magic Probe).
3. **`bugc2_app_offset`:** Links at `0x08001000` and copies the Cortex-M0 vector table into SRAM (`0x20000000`) on startup so the app can run behind a 4 KB I2C IAP bootloader.
