# odderon-innova-bridge

Clean-room open-source firmware (`v1.0`), USB-C bootloader, 9-view TFT UI with a 2x4 tool launcher, 896 KB standalone black-box drive logger, dual Wi-Fi + BLE ELM327 bridge, and Linux/SocketCAN/MQTT host toolkit that repurposes an **Innova 5310 CarScan Inspector** (`STM32F427ZIT6` + `CARMD 52-1001-L` OBD-II ASIC + `ESP32-WROOM-32D`) into an unlocked CAN / OBD-II / UDS diagnostic and telemetry tool.

Boots strictly `READ-ONLY` by default every time, with physically confirmed, parked-only bidirectional UDS service capabilities.

Verified live on a **2024 Honda Accord Hybrid** (6 responding ECUs over 29-bit 500 kbps ISO-15765-4 CAN, `ESR = 0x00000000` zero errors), both tethered over USB-C (`/dev/ttyACM0`, Lawicel SLCAN / `slcand` / MQTT / JSONL) and standalone in-car with live gauges and wireless ELM327.

---

## Hardware & Firmware Photos

| `v1.0` 2x4 Tools Menu (`READ-ONLY`) | `STM32F427ZIT6` (2 MB Flash) | `ESP32-WROOM-32D` + PCB Rev |
| :---: | :---: | :---: |
| ![Odderon 5310 v1.0 Tools Menu](docs/images/01-odderon-5310-live.jpg) | ![STM32F427ZIT6 macro](docs/images/02-stm32f427-swd.jpg) | ![ESP32-WROOM-32D and PCB silkscreen](docs/images/03-esp32-wroom-32d.jpg) |

| `CARMD 52-1001-L` OBD ASIC | SPI1 Test Point Map (`TP18-TP21`) | Nucleo-G491RE Bench Bringup |
| :---: | :---: | :---: |
| ![CARMD 52-1001-L QFN-56](docs/images/04-carmd-52-1001-l-asic.jpg) | ![Annotated SPI1 test points](docs/images/05-spi1-testpoints-annotated.jpg) | ![Nucleo SWD and SPI bench setup](docs/images/06-nucleo-bench.jpg) |

---

## Architecture Overview

| Layer | Implementation | Highlights |
| --- | --- | --- |
| **Sector-0 USB-C Recovery Bootloader** | `firmware/stm32f427_usb_bootloader/` (`0x08000000`) | 3.8 KB bare-metal `USB_OTG_HS` (`PB14/PB15`) CDC-ACM (`1209:0D5B`), pre-erase 48 KB size/vector validation + CRC32-verified OTA flashing in ~0.5s via `tools/usb_boot_flash.py`; holding any front button (`PF1..PF6`) at USB plug-in forces recovery mode (cold boot checks app vector bounds, not a persisted CRC). |
| **Clean-Room Odderon CAN/OBD-II/UDS App (`v1.1`)** | `firmware/stm32f427_odderon_can/` (`0x08004000`, 48 KiB slot) | USB-C Lawicel SLCAN (`1209:0D53`), verified `CARMD 52-1001-L` HS-CAN (pins 6/14) and experimental MS-CAN (pins 3/11) mux, auto-protocol detection (`500k`/`250k`/`125k` x `11b`/`29b`), ISO-TP Mode `01/02/03/07/09/0A` + UDS `0x19` DTC scan of observed responders + UDS `0x22` ReadDID, 896 KB Bank-2 Flash standalone black-box logger (~16 hr @ 1 Hz), live 0-30/0-60 MPH timer, 12V battery health tracker, I/M emissions readiness, 2-step physical-confirmed Service Menu, Stealth screen-off mode, Hybrid bezel LEDs + thermal/12V watchdog, all 9 buttons, and magnetic buzzer (`PF13`). |
| **Wireless Wi-Fi & BLE ELM327 (`ESP32-WROOM-32D`)** | `firmware/stm32f427_odderon_can/esp32.c` | Standard **`ELM327 v1.5`** (with `ATSH` custom ECU headers) over **Wi-Fi SoftAP (`Odderon-5310` / `odderon5310`, TCP `192.168.4.1:35000`)** AND **Bluetooth LE (`Odderon5310`, GATT `0xFFE0` / `0xFFE4` Notify / `0xFFE9` Write)**. Strictly `READ-ONLY` by default; unlocks full UDS/Mode `04` when physically unlocked on the 5310. |
| **Built-in 320x240 TFT LCD UI** | `firmware/stm32f427_odderon_can/lcd.c` | 9 live views over 8-bit `FMC_NE3` (`MADCTL=0xA0`, RGB565): **2x4 Tools Menu** (`M`), **Cluster** (`LD`), **Graph + 0-60 + 12V Health** (`LD` again), **Monitor**, **Service**, **DTCs** (`FF/DTC`), **I/M Readiness & Fuel Trims** (`FF/DTC` again), **Wireless** (`S`, press again for Stealth screen-off), and **Black-Box Logger**. |
| **Host CLI, Live TUI, SocketCAN & MQTT Bridge** | `src/odderon_innova_bridge/` | `can-status`, `can-obd`, `can-stream`, `can-live-tui`, `can-discover-pids`, `can-dtcs`, `can-readiness`, `can-freeze-frame`, `can-battery-test`, `can-vin`, `can-scan-all`, `can-ecu-info`, `can-uds`, `can-sniff`, `can-view`, `can-blackbox`, `can-backlight`, plus native Linux `slcand` SocketCAN. |

---

## Live 2024 Honda Accord Proof (`evidence/accord_live_can_obd.json`)

Captured live over USB-C from the 2024 Honda Accord Hybrid with `ESR = 0x00000000` (zero errors across 6 responding ECUs: `0x18DAF110`, `0x18DAF101`, `0x18DAF102`, `0x18DAF106`, `0x18DAF107`, `0x18DAF1EF`):

| Signal | Mode 01 PID | Live Reading |
| --- | --- | --- |
| **HV Battery SOC** | `0x5B` | `20.78%` |
| **12V Bus Voltage** | `0x42` | `14.517 V` (DC-DC active) |
| **Fuel Level** | `0x2F` | `47.45%` |
| **Coolant Temp** | `0x05` | `28.0 °C` (`82.4 °F`) |
| **Engine RPM** | `0x0C` | `0 rpm` (EV mode) |
| **Vehicle Speed** | `0x0D` | `0 km/h` (`0 mph`) |
| **Throttle Position** | `0x11` | `17.65%` |

---

## Quickstart

### 1. Host CLI (OBD-II, Streaming, MQTT, SocketCAN)
```bash
cd ~/Projects/odderon-innova-bridge
.venv/bin/pip install -e .

# Check 5310 firmware, U6 ASIC registers, PHY echo & CAN1 loopback
.venv/bin/innova-bridge can-status

# One-shot read-only Mode 01 snapshot (29-bit Honda default; pass --std11 for 11-bit)
.venv/bin/innova-bridge can-obd --pids 00,0C,0D,05,5B,42,2F,11

# Discover all supported Mode 01 PIDs across every responding ECU
.venv/bin/innova-bridge can-discover-pids

# Continuous live telemetry stream -> JSONL file and/or Odderon MQTT broker
.venv/bin/innova-bridge can-stream --interval 0.5 --jsonl captures/drive.jsonl
.venv/bin/innova-bridge --mqtt-broker 127.0.0.1 --mqtt-topic odderon/innova/5310/live can-stream

# Passive hardware Listen-Only raw CAN sniff (SILM=1, physically cannot transmit)
.venv/bin/innova-bridge can-sniff --duration 5

# Replay the synthetic SRS regression with no device access
.venv/bin/innova-bridge can-scan-all --profile tests/fixtures/srs_profile.json \
  --replay tests/fixtures/srs_replay.json --output /tmp/srs-replay.jsonl
# For Rhonda profile, coverage, and commissioning see docs/RHONDA-DIAGNOSTICS.md.

# Read MIL + Stored (03), Pending (07), and Permanent (0A) DTCs (ISO-TP multi-frame)
.venv/bin/innova-bridge can-dtcs

# Read vehicle VIN via Mode 09 PID 02
.venv/bin/innova-bridge can-vin

# Read ECU identity (VIN, part #, SW/HW version) via strictly read-only UDS 0x22
.venv/bin/innova-bridge can-ecu-info

# Send UDS diagnostic commands (read-only immediate; writes require --i-understand-risks + physical 5310 Pro Unlock)
.venv/bin/innova-bridge can-uds 18DA10F1 22F190
.venv/bin/innova-bridge can-uds 18DA10F1 1003 --i-understand-risks

# Smog I/M Readiness, Mode 02 Freeze Frame, 12V Battery Health Test, and Live Terminal TUI
.venv/bin/innova-bridge can-readiness
.venv/bin/innova-bridge can-freeze-frame
.venv/bin/innova-bridge can-battery-test --duration 10
.venv/bin/innova-bridge can-live-tui

# Switch the 5310 built-in TFT LCD view or backlight remotely (or use the 9 physical front buttons)
.venv/bin/innova-bridge can-view menu
.venv/bin/innova-bridge can-view cluster
.venv/bin/innova-bridge can-view blackbox
.venv/bin/innova-bridge can-backlight off

# Inspect, export to JSONL, or wipe the 896 KB standalone Bank-2 Flash black-box drive logger
.venv/bin/innova-bridge can-blackbox
.venv/bin/innova-bridge can-blackbox --export captures/blackbox.jsonl
.venv/bin/innova-bridge can-blackbox --clear

# Native Linux SocketCAN (read-only Listen-Only mode via slcand)
sudo slcand -o -c -s6 /dev/ttyACM0 can0 && sudo ip link set up can0 && candump can0
```

### 2. Building & Flashing Firmware Over USB-C (~0.2s, Case Closed)
```bash
cd ~/Projects/odderon-innova-bridge/firmware/stm32f427_odderon_can
make flash
```

---

## Safety Interlocks (Enforced in Firmware & CLI)

- **Always boots strictly `READ-ONLY` (`pro_unlocked = false`):**
  - `L` opens `CAN1` in **hardware Listen-Only (`CAN_BTR.SILM=1`)** — silicon physically cannot drive dominant bits onto the CAN bus.
  - `O` opens `CAN1` in **Read-Only OBD-II/UDS mode** where firmware strictly whitelists ONLY standard read-only queries (Modes `0x01`, `0x03`, `0x07`, `0x09`, `0x0A`, UDS `0x19` subfunctions `01`/`02`/`0A`, UDS `0x22` ReadDataByIdentifier, and ISO-TP Flow Control `0x30`). All writes and arbitrary CAN IDs are rejected (`\x07` / `?`) and counted in `blocked_hex`.
- **Hardware-Confirmed Service & Timed `PRO WRITE` Mode (View 4 `SERVICE`):**
  - Bidirectional actions (`Clear DTCs 04+14`, `UDS 11 03 Soft Reset`, `UDS 10 03 Extended Session`, and timed 5-minute `PRO WRITE` unlock for UDS `0x2E`/`0x2F`/`0x31` + raw SLCAN/ELM327 TX) **cannot be unlocked remotely** — they require explicit **2-step physical confirmation (`ENTER`)** on the 5310's own buttons with a red warning modal.
  - **Parked-Only Interlock:** Refuses write/reset actions whenever vehicle speed > 0 km/h and **immediately auto-locks** if the vehicle begins moving.
  - **Unmistakable Physical Indicators:** While `PRO WRITE` is unlocked, the screen header switches to a red **`PRO WRITE`** badge, the **Right + Middle LEDs** stay active/blinking as a physical warning, pressing the top-left **ERASE** button instantly relocks, and a **5-minute auto-lock timer** always returns the unit to `READ-ONLY`.

---

## Documentation & Preserved Evidence

- [docs/USER_MANUAL.md](docs/USER_MANUAL.md) — Complete printable User Manual covering all 9 buttons, all 7 TFT views, LED meanings, BLE/Wi-Fi ELM327 setup, safety interlocks, CLI commands, and USB-C recovery.
- [v1.1 diagnostic core, simulation, and flash layout](docs/DIAGNOSTIC-CORE-V1.1.md)
- [Rhonda diagnostics and commissioning](docs/RHONDA-DIAGNOSTICS.md)
- [docs/STM32F427_HARDWARE_MAP.md](docs/STM32F427_HARDWARE_MAP.md) — Complete verified PCB `3100RS_3150RS_5310_5410_5034_REVC` hardware map (`STM32F427ZIT6`, `CARMD 52-1001-L` SPI1 pin-mux, `CAN1`, `USB_OTG_HS`, `FMC_NE3` TFT LCD, `ESP32-WROOM-32D`).
- [evidence/accord_live_can_obd.json](evidence/accord_live_can_obd.json) — Live 2024 Honda Accord 6-ECU OBD-II telemetry captured through Odderon 5310 `v0.4`.
- [evidence/5310_car_periph_snapshot.json](evidence/5310_car_periph_snapshot.json) — Live stock in-car peripheral register snapshot via SWD.
- [evidence/5310_u6_spi1_12v_capture.txt](evidence/5310_u6_spi1_12v_capture.txt) — Passive 3-wire SPI1 capture of stock `STM32F427` → `CARMD 52-1001-L` protocol initialization.
- [docs/USB_PROTOCOL.md](docs/USB_PROTOCOL.md), [docs/BLE_PROTOCOL.md](docs/BLE_PROTOCOL.md), [docs/RESEARCH_NOTES.md](docs/RESEARCH_NOTES.md) — Archived stock Innova 5310 USB HID & BLE reverse-engineering proof showing why stock firmware cannot stream live PIDs or raw CAN.

---

## Disclaimer & License

- **Independent project:** Not affiliated with, endorsed by, or supported by Innova Electronics. No stock Innova firmware, proprietary databases, or binaries are included in this repository.
- **Irreversible stock flash erase:** Unlocking the STM32F427 via SWD (`RDP Level 1 -> Level 0`) performs a chip mass erase and permanently deletes the factory Innova firmware. Make sure you are comfortable with that before flashing a scanner.
- **Vehicle safety:** This firmware defaults to strict `READ-ONLY` mode on every boot. Bidirectional UDS commands and writes are intended for parked diagnostic use only and are used entirely at your own risk.
- **License:** [MIT](LICENSE)
