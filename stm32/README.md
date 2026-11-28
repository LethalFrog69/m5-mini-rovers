# BugC2 / RoverC-Pro Custom STM32F030 Firmware

Modular PlatformIO (`stm32cube`) firmware for the M5Stack **BugC2** (`STM32F030F4P6`, 16 KB Flash / 4 KB RAM) and **RoverC-Pro** (`STM32F030C8T6`, 64 KB Flash / 8 KB RAM) co-processors, featuring a two-stage smoothed battery ADC driver (BugC2), hardware PWM + auto-detaching servo outputs (RoverC-Pro), live I2C-tunable motor conditioning (deadband, slew-rate limiting, voltage feed-forward), active short-braking, and build profiles for **SEGGER J-Link EDU Mini**, **FLIRC Jeff Probe**, and **I2C IAP Bootloader chaining**.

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
| `0x0A` | R/W | `15` | **RoverC-Pro:** Servo idle auto-detach timeout (`× 100 ms`, `15` = 1.5 s) |
| `0x10`–`0x13` | W / R/W | — | **BugC2:** RGB LED 4-byte burst `[idx, R, G, B]`<br>**RoverC-Pro (`0x10`–`0x11`):** Servo 0–1 angle (`0`–`180°`) |
| `0x20`–`0x23` | R | `0` | **BugC2 (`0x20`):** Smoothed battery 8-bit ADC (`adc12 >> 4`)<br>**RoverC-Pro (`0x20`–`0x23`):** Servo 0–1 pulse width (`uint16_t` big-endian µs) |
| `0x30`–`0x31` | R | `0` | **BugC2:** Smoothed battery 12-bit ADC (`LSB`, `MSB`) |
| `0x40`–`0x43` | R | `0` | Applied post-curve motor 0–3 speed (`int8_t`, `-100` to `+100`) |
| `0xFD` | W | — | Two-byte unlock (`0xB0`, `0x07`) to enter 2 KB I2C IAP bootloader |
| `0xFE` | R | `0xA3` | Firmware mode signature (`0xA3` = App, `0xB0` = Bootloader) |

## Build & Flash Profiles (`platformio.ini`)

1. **`bugc2_jlink` / `bugc2_jeff_probe`:** Standalone BugC2 full 16 KB @ `0x08000000`.
2. **`roverc_pro_jlink` / `roverc_pro_jeff_probe`:** Standalone RoverC-Pro full 64 KB @ `0x08000000`.
3. **`bugc2_bl` / `roverc_pro_bl`:** Bare-metal 2 KB I2C IAP bootloaders (`0x08000000–0x080007FF`).
4. **`bugc2_app` / `roverc_pro_app`:** OTA-ready apps @ `0x08000800` with SRAM vector remap and `AppMeta_t` + CRC-32 stamping (`scripts/stamp_app.py`), outputting `dist/*_app_ota.bin`, merged `dist/*_combined.hex`/`.bin`, and `Rover/src/bundled_stm32_*.h`.

## One-Time Bootloader Install & M5Stick I2C OTA

1. Build bootloaders before OTA apps:
   ```powershell
   & "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e bugc2_bl -e roverc_pro_bl -e bugc2_app -e roverc_pro_app
   ```
2. Flash `dist/bugc2_combined.hex` or `dist/roverc_pro_combined.hex` once via SWD (J-Link `loadbin` `.bin 0x08000000` or Jeff Probe GDB `load` `.hex`).
3. Thereafter, update the STM32 over I2C (`0x38`) directly from the M5Stick Web UI (**STM32 I2C Bootloader** card -> **Flash Bundled FW**, **Upload .bin**, or **Recovery Catch (5s)**) or via `'f'` over `115200`-baud serial.

---

## SWD Wiring & Programming Guide (J-Link & Jeff Probe)

Both the **SEGGER J-Link EDU Mini** and the **FLIRC Jeff Probe** use a 10-pin (2×5, 1.27 mm) Cortex Debug ribbon cable. Plug that cable into the 2×5 side of an **Adafruit #2094 (2×10 to 2×5 SWD Adapter)**, then run 5 female-to-male (or pogo-pin) jumper wires from the 2×10 (2.54 mm) header to the unpopulated 5-pin SWD pads (**`P5`** on BugC2 or **`ISP`** on RoverC-Pro — both share the same top-to-bottom order `V, C, D, R, G`):

| Robot SWD Pad (Top -> Bottom) | Signal | Adafruit #2094 Pin (2×10) | Notes |
| :---: | :--- | :---: | :--- |
| **1 (`V`)** | `+3.3V` (`VTref`) | **Pin 1** | Voltage reference from target |
| **2 (`C`)** | `SWCLK` | **Pin 9** (`TCK/SWCLK`) | SWD clock |
| **3 (`D`)** | `SWDIO` | **Pin 7** (`TMS/SWDIO`) | SWD bidirectional data |
| **4 (`R`)** | `NRST` | **Pin 15** (`nRESET`) | Hardware reset |
| **5 (`G`)** | `GND` | **Pin 4** (or any even pin `4`–`20`) | Common ground |

> [!IMPORTANT]
> **Target Power & Safety Rules**
> - **J-Link EDU Mini** does **not** supply target power — power the robot (battery switch ON or M5StickC plugged into USB) so `VTref` measures `~3.3V`.
> - **Jeff Probe** defaults to target power off (`tpwr disable`); leave `tpwr` disabled when the robot is powered via M5StickC/battery so you don't back-feed `3.3V`.
> - **Before erasing or flashing any untouched board**, confirm Readout Protection is **Level 0 (unlocked)** (lower halfword at `0x1FFFF800` is `0x55AA`) and save a backup of its stock flash and option bytes.

---

### Option 1: SEGGER J-Link EDU Mini (`JLink.exe` + PlatformIO)

Use target `-Device STM32F030F4` (16 KB, `0x4000`) for **BugC2** or `-Device STM32F030C8` (64 KB, `0x10000`) for **RoverC-Pro**.

#### 1. Check Flash Size & RDP Status
Run in PowerShell (example for RoverC-Pro; swap `-Device STM32F030F4` for BugC2):
```powershell
@'
r
h
mem32 0x40015800 1
mem16 0x1FFFF7CC 1
mem32 0x1FFFF800 4
qc
'@ | Set-Content "$env:TEMP\jlink_check.jlink"

& "C:\Program Files\SEGGER\JLink_V998\JLink.exe" -NoGui 1 -ExitOnError 1 `
  -Device STM32F030C8 -If SWD -Speed 4000 -CommanderScript "$env:TEMP\jlink_check.jlink"
```
Expected values:
- `0x40015800` (`DBGMCU_IDCODE`): `0x20006440` (STM32F030)
- `0x1FFFF7CC` (`FLASHSIZE`): `0x0010` (`16 KB` on BugC2) or `0x0040` (`64 KB` on RoverC-Pro)
- `0x1FFFF800` (Option Bytes): `00FF55AA` (lower halfword `0x55AA` = **RDP Level 0, unlocked**)

#### 2. Extract / Back Up Stock Flash & Option Bytes
```powershell
# For BugC2: STM32F030F4 and 0x4000 bytes; for RoverC-Pro: STM32F030C8 and 0x10000 bytes
@'
r
h
savebin C:\Temp\stock_flash.bin 0x08000000 0x10000
savebin C:\Temp\option_bytes.bin 0x1FFFF800 0x10
g
qc
'@ | Set-Content "$env:TEMP\jlink_dump.jlink"

& "C:\Program Files\SEGGER\JLink_V998\JLink.exe" -NoGui 1 -ExitOnError 1 `
  -Device STM32F030C8 -If SWD -Speed 4000 -CommanderScript "$env:TEMP\jlink_dump.jlink"
```

#### 3. Build & Flash Custom Firmware via PlatformIO
```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"

# BugC2:
& $pio run -e bugc2_jlink -t upload

# RoverC-Pro:
& $pio run -e roverc_pro_jlink -t upload
```

#### 4. Restore Stock Firmware from `backups/`
```powershell
# BugC2: backups\bugc2_stock_16kb.bin (-Device STM32F030F4)
# RoverC-Pro: backups\roverc_pro_stock_64kb.bin (-Device STM32F030C8)
@'
r
h
loadbin C:\Local\Development\PlatformIO\bugc2-stm32-fw\backups\roverc_pro_stock_64kb.bin 0x08000000
verifybin C:\Local\Development\PlatformIO\bugc2-stm32-fw\backups\roverc_pro_stock_64kb.bin 0x08000000
r
g
qc
'@ | Set-Content "$env:TEMP\jlink_restore.jlink"

& "C:\Program Files\SEGGER\JLink_V998\JLink.exe" -NoGui 1 -ExitOnError 1 `
  -Device STM32F030C8 -If SWD -Speed 4000 -CommanderScript "$env:TEMP\jlink_restore.jlink"
```

---

### Option 2: FLIRC Jeff Probe / Black Magic Probe (`arm-none-eabi-gdb` + PlatformIO)

The Jeff Probe exposes two USB CDC COM ports: **`MI_00`** is the **Black Magic GDB Server** port (used here), and `MI_02` is the UART port. Find the GDB COM port on Windows:
```powershell
Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match 'VID_1D50&PID_6018&MI_00' } |
  Select-Object FriendlyName, InstanceId
```
In GDB/PlatformIO on Windows, pass the port as `\\.\COM7` (replace `COM7` with your port). Always use **forward slashes `/`** for file paths passed to GDB commands.

#### 1. Check Flash Size & RDP Status
On Black Magic Probe, GDB's target memory map only lists Flash and SRAM, so you **must** run `set mem inaccessible-by-default off` before reading system/option-byte addresses (otherwise GDB prints `Cannot access memory`):
```powershell
$gdb = "$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-gdb.exe"
& $gdb --batch `
  -ex "target extended-remote \\.\COM7" `
  -ex "monitor swdp_scan" `
  -ex "attach 1" `
  -ex "set mem inaccessible-by-default off" `
  -ex "monitor option" `
  -ex "x/1wx 0x40015800" `
  -ex "x/1hx 0x1FFFF7CC" `
  -ex "x/4wx 0x1FFFF800" `
  -ex "detach"
```
Expected output:
- `Target voltage: 3.3V` and target `#1 STM32F05`
- `monitor option` -> `0x1FFFF800: 0x55AA` (**RDP Level 0, unlocked**)
- `0x40015800`: `0x20006440` | `0x1ffff7cc`: `0x0010` (16 KB BugC2) or `0x0040` (64 KB RoverC-Pro)

#### 2. Extract / Back Up Stock Flash & Option Bytes
```powershell
# BugC2 end address: 0x08004000 (16 KB); RoverC-Pro end address: 0x08010000 (64 KB)
$gdb = "$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-gdb.exe"
& $gdb --batch `
  -ex "target extended-remote \\.\COM7" `
  -ex "monitor swdp_scan" `
  -ex "attach 1" `
  -ex "set mem inaccessible-by-default off" `
  -ex "dump binary memory C:/Temp/stock_flash.bin 0x08000000 0x08010000" `
  -ex "dump binary memory C:/Temp/option_bytes.bin 0x1FFFF800 0x1FFFF810" `
  -ex "detach"
```

#### 3. Build & Flash Custom Firmware via PlatformIO (Recommended)
```powershell
$pio = "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe"

# BugC2:
& $pio run -e bugc2_jeff_probe -t upload --upload-port \\.\COM7

# RoverC-Pro:
& $pio run -e roverc_pro_jeff_probe -t upload --upload-port \\.\COM7
```
Or flash an already-built `.elf` directly with GDB (`load` + `compare-sections` + `kill`):
```powershell
$gdb = "$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-gdb.exe"
& $gdb --batch "C:/Local/Development/PlatformIO/bugc2-stm32-fw/.pio/build/roverc_pro_jeff_probe/firmware.elf" `
  -ex "set confirm off" `
  -ex "target extended-remote \\.\COM7" `
  -ex "monitor swdp_scan" `
  -ex "attach 1" `
  -ex "load" `
  -ex "compare-sections" `
  -ex "kill"
```
GDB `kill` normally releases the STM32 to run immediately; if the target remains halted, run `-ex "monitor hard_srst"`.

#### 4. Restore Stock Firmware from `backups/`
> [!NOTE]
> Do **not** use GDB's `restore` command to write STM32 flash — Black Magic Probe only programs flash via GDB `load`. Convert the raw `.bin` backup into an Intel HEX file first with `arm-none-eabi-objcopy`:
```powershell
$bin = "$env:USERPROFILE\.platformio\packages\toolchain-gccarmnoneeabi\bin"
& "$bin\arm-none-eabi-objcopy.exe" -I binary -O ihex --change-addresses 0x08000000 `
  "C:\Local\Development\PlatformIO\bugc2-stm32-fw\backups\roverc_pro_stock_64kb.bin" `
  "C:\Temp\roverc_pro_stock.hex"

& "$bin\arm-none-eabi-gdb.exe" --batch "C:/Temp/roverc_pro_stock.hex" `
  -ex "set confirm off" `
  -ex "target extended-remote \\.\COM7" `
  -ex "monitor swdp_scan" `
  -ex "attach 1" `
  -ex "load" `
  -ex "compare-sections" `
  -ex "kill"
```

---

### Post-Flash Verification (Both Probes)

1. Confirm **`Base: OK (0xA3)`** appears on the M5StickC LCD and the **STM32 Motor Tuning (0xA3)** card appears in the ESP32 Web UI.
2. Or open the M5StickC USB serial port at `115200` baud and send **`p`** to dump the `0x38` register table (`0xFE` should equal `A3`).
