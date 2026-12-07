# odderon-innova-bridge

Clean-room, strictly **read-only** open-source firmware, USB-C bootloader, live TFT cluster UI, and Linux/MQTT host toolkit that repurposes an **Innova 5310 CarScan Inspector** (`STM32F427ZIT6` + `CARMD 52-1001-L` OBD-II ASIC) into a programmable **Odderon Lab CAN & OBD-II telemetry interface**.

Verified live on a **2024 Honda Accord Hybrid** (6 responding ECUs over 29-bit 500 kbps ISO-15765-4 CAN, `ESR = 0x00000000` zero errors) — both **tethered over USB-C** (`/dev/ttyACM0`, Lawicel SLCAN / `slcand` / MQTT / JSONL) and **standalone in-car** with a live 320×240 Odderon Hybrid Gauge Cluster on the 5310's built-in screen.

---

## Architecture Overview

| Layer | Implementation | Highlights |
| --- | --- | --- |
| **Unbrickable Sector-0 USB-C Bootloader** | `firmware/stm32f427_usb_bootloader/` (`0x08000000`) | 3.8 KB bare-metal `USB_OTG_HS` (`PB14/PB15`) CDC-ACM (`1209:0D5B`), CRC32 verified OTA flashing in ~0.2s via `tools/usb_boot_flash.py`; holding any front button (`PF1..PF6`) at plug-in forces recovery mode. |
| **Clean-Room Odderon CAN/OBD-II App (`v0.7`)** | `firmware/stm32f427_odderon_can/` (`0x08004000`) | USB-C Lawicel SLCAN (`1209:0D53`), verified `CARMD 52-1001-L` HS-CAN (pins 6/14) & MS-CAN (pins 3/11) mux driver, auto-protocol detection (`500k`/`250k`/`125k` × `11b`/`29b`), All-System ISO-TP Mode `01/03/07/09/0A` + UDS `0x19` multi-module DTC scanner, 2-step physical-confirmed DTC clear (`ERASE` + `ENTER` on-device only), all 9 buttons, all 3 status LEDs (`PG12`/`PG13`/`PF14`), and piezo buzzer (`PF7`). |
| **Wireless Wi-Fi & BLE ELM327 (`ESP32-WROOM-32D`)** | `firmware/stm32f427_odderon_can/esp32.c` | Standard strictly read-only **`ELM327 v1.5`** over **Wi-Fi SoftAP (`Odderon-5310` / `odderon5310`, TCP `192.168.4.1:35000`)** AND **Bluetooth LE (`Odderon5310`, GATT `0xFFE0` / `0xFFE4` Notify / `0xFFE9` Write)** — compatible with `Car Scanner`, `Odderon Vehicle`, `python-OBD`, and multi-car CAN vehicles. |
| **Built-in 320×240 TFT LCD UI** | `firmware/stm32f427_odderon_can/lcd.c` | 4 live views over 8-bit `FMC_NE3` (`MADCTL=0xA0`, RGB565): **Cluster** (`LD`), **Monitor** (`M`), **DTCs & Readiness** (`FF/DTC`), and **Wireless** (`S`), plus `LINK` to toggle Wi-Fi+BLE and safety-locked `ERASE` for mute. |
| **Host CLI, SocketCAN & MQTT Bridge** | `src/odderon_innova_bridge/` | `can-status`, `can-obd`, `can-stream` (JSONL + MQTT), `can-discover-pids`, `can-dtcs`, `can-vin`, `can-sniff`, `can-view`, plus native Linux `slcand` SocketCAN. |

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

# Full All-System read-only scan (OBD-II 01/03/07/0A/09 + UDS 0x19 across ABS/SRS/BCM/EPS/ADAS/PCM + descriptions)
.venv/bin/innova-bridge can-scan-all
.venv/bin/innova-bridge can-scan-all --std11                  # Toyota/Ford/GM/VW/Subaru 11-bit cars
.venv/bin/innova-bridge can-scan-all --std11 --mscan --bitrate 125000  # Ford/Mazda MS-CAN pins 3 & 11

# Read MIL + Stored (03), Pending (07), and Permanent (0A) DTCs (ISO-TP multi-frame)
.venv/bin/innova-bridge can-dtcs

# Read vehicle VIN via Mode 09 PID 02
.venv/bin/innova-bridge can-vin

# Switch the 5310 built-in TFT LCD view remotely (or use the 9 physical front buttons)
.venv/bin/innova-bridge can-view cluster
.venv/bin/innova-bridge can-view dtcs
.venv/bin/innova-bridge can-view wireless

# Native Linux SocketCAN (read-only Listen-Only mode via slcand)
sudo slcand -o -c -s6 /dev/ttyACM0 can0 && sudo ip link set up can0 && candump can0
```

### 2. Building & Flashing Firmware Over USB-C (~0.2s, Case Closed)
```bash
cd ~/Projects/odderon-innova-bridge/firmware/stm32f427_odderon_can
make flash
```

---

## Safety Constraints (Enforced in Firmware)

- **Strictly read-only on vehicles:**
  - `L` opens `CAN1` in **hardware Listen-Only (`CAN_BTR.SILM=1`)** — silicon physically cannot drive dominant bits onto the CAN bus.
  - `O` opens `CAN1` in **Read-Only OBD-II mode** where firmware strictly whitelists ONLY standard SAE J1979 read-only queries (Modes `0x01`, `0x03`, `0x07`, `0x09`, `0x0A` on `0x7DF`, `0x18DB33F1`, `0x18DA10F1`) and ISO-TP Flow Control (`0x30`).
  - **Remote interfaces (USB-C SLCAN, Wi-Fi ELM327, BLE ELM327) are 100% strictly read-only:** Mode `04`, UDS `0x14`, UDS writes (`0x2E`/`0x2F`/`0x31`), and arbitrary CAN TX are always rejected remotely (`\x07` / `?`) and counted in `blocked_hex`.
  - **On-device 2-step physical DTC Clear:** Only standard SAE J1979 Mode `04` + UDS `0x14 FF FF FF` can be sent — and **only** via the physical 5310 buttons by navigating to the **DTC screen (`FF/DTC`)**, pressing the **Red `ERASE` button (`PF2`)**, and confirming with **`ENTER ↵` (`PF1`)** within 6 seconds (any other button or timeout cancels safely).

---

## Documentation & Preserved Evidence

- [docs/STM32F427_HARDWARE_MAP.md](docs/STM32F427_HARDWARE_MAP.md) — Complete verified PCB `3100RS_3150RS_5310_5410_5034_REVC` hardware map (`STM32F427ZIT6`, `CARMD 52-1001-L` SPI1 pin-mux, `CAN1`, `USB_OTG_HS`, `FMC_NE3` TFT LCD, `ESP32-WROOM-32D`).
- [evidence/accord_live_can_obd.json](evidence/accord_live_can_obd.json) — Live 2024 Honda Accord 6-ECU OBD-II telemetry captured through Odderon 5310 `v0.4`.
- [evidence/5310_car_periph_snapshot.json](evidence/5310_car_periph_snapshot.json) — Live stock in-car peripheral register snapshot via SWD.
- [evidence/5310_u6_spi1_12v_capture.txt](evidence/5310_u6_spi1_12v_capture.txt) — Passive 3-wire SPI1 capture of stock `STM32F427` → `CARMD 52-1001-L` protocol initialization.
- [docs/USB_PROTOCOL.md](docs/USB_PROTOCOL.md), [docs/BLE_PROTOCOL.md](docs/BLE_PROTOCOL.md), [docs/RESEARCH_NOTES.md](docs/RESEARCH_NOTES.md) — Archived stock Innova 5310 USB HID & BLE reverse-engineering proof showing why stock firmware cannot stream live PIDs or raw CAN.
