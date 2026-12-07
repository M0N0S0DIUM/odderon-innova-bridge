# Odderon 5310 Pro Diagnostic & Telemetry Tool — User Manual (`v0.9`)

> Repurposed **Innova 5310 CarScan Inspector** running clean-room open-source **Odderon Lab `v0.9`** firmware.
> Compatible with **2008+ CAN OBD-II vehicles** (`500k` / `250k` / `125k`, `11-bit` & `29-bit`, HS-CAN pins 6/14 & MS-CAN pins 3/11).

---

## 1. Quick Start

1. **Standalone In-Car:** Plug the OBD-II cable into the vehicle's diagnostic port with ignition **ON** (or engine/hybrid READY). The 5310 automatically detects the vehicle's CAN bitrate and addressing (`500k/250k` × `29-bit/11-bit`) and displays live gauges on the **`CLUSTER`** screen.
2. **Wireless Phone / Tablet (`ELM327 v1.5`):**
   - **Bluetooth LE:** Connect in *Car Scanner*, *OBD Fusion*, *Odderon Vehicle*, or any BLE ELM327 app to **`Odderon5310`** (GATT Service `0xFFE0`, Notify `0xFFE4`, Write `0xFFE9`).
   - **Wi-Fi SoftAP:** Join Wi-Fi SSID **`Odderon-5310`** (password **`odderon5310`**) and point your OBD app to TCP **`192.168.4.1:35000`**.
3. **USB-C Laptop / Linux Host:** Plug USB-C into a Linux host (`/dev/ttyACM0`, VID:PID `1209:0D53`) for the `innova-bridge` CLI, JSONL/MQTT logging, native SocketCAN (`slcand`), and 0.4-second OTA firmware updates.

---

## 2. Front-Panel Button Map (All 9 Buttons)

| Button | Position | Primary Action | Secondary / Context Action |
| :--- | :--- | :--- | :--- |
| **`LD`** | Bottom-Right | **Cluster** (View 0) | Press again to toggle **Graph / 0–60 Timer / 12V Health** (View 5) |
| **`FF/DTC`** | Bottom-Left | **All-System DTC Scan** (View 2) | Press again to toggle **Smog I/M Readiness & Fuel Trims** (View 6) |
| **`M`** | Middle-Right | **CAN Bus Monitor** (View 1) | Press again to toggle **Pro Service Menu** (View 4) |
| **`S`** | Middle-Left | **Wireless Status** (View 3) | Shows Wi-Fi AP & BLE GATT status |
| **`LINK`** | Top-Right | **Toggle Wi-Fi + BLE Radio** | Switches ESP32 wireless bridge ON/OFF and opens Wireless view |
| **`UP ▲` / `DOWN ▼`** | Top/Bottom Center | Cycle all 7 views | Scrolls DTC list (View 2), selects menu item (View 4), switches live graph channel (View 5) |
| **`ENTER ↵`** | Center | Action / Confirm | Rescans DTCs (View 2), confirms warning modal (View 4), resets 0–60 timer & graph (View 5) |
| **`ERASE`** | Top-Left | **Instant Lock / Mute / Erase** | If `PRO WRITE` is unlocked → **immediately locks back to `READ-ONLY`**. On DTC screen → opens 2-step Clear DTCs confirmation. Elsewhere → toggles buzzer **MUTE**. |

---

## 3. Status Indicator LEDs (Top Bezel — Left to Right)

| LED Position | Normal `READ-ONLY` Meaning | `PRO WRITE` Unlocked Meaning |
| :--- | :--- | :--- |
| **Left LED** | **Solid ON** — Healthy / Ready / No active faults | **OFF** |
| **Middle LED** | **ON** — Scanning, Wi-Fi/BLE starting, or Pending/Permanent DTC present | **Fast Blinking** — Bidirectional Write Mode Active Warning |
| **Right LED** | **ON** — Check Engine (MIL) ON, Stored DTC present, or blocked write attempt | **Solid ON** — Bidirectional Write Mode Active Warning |

---

## 4. The 7 Live Screens

0. **`CLUSTER`** — 6 live cards: **Speed (MPH)**, **HV Battery SOC (%) + bar**, **Engine RPM / EV Mode**, **Fuel Tank (%) + bar**, **Coolant Temp (°F / °C)**, and **12V Bus Voltage + DC-DC status**.
1. **`MONITOR`** — Live CAN1 status, bitrate (`500k`/`250k`/`125k`), active pin-mux (`HS P6/14` or `MS P3/11`), U6 ASIC health (`0x0A`), RX/TX/Blocked frame counts, CAN Error Status Register (`ESR`), and last raw CAN frame.
2. **`DTCS`** — All-System fault scanner combining SAE J1979 Modes `03` (Stored), `07` (Pending), `0A` (Permanent) AND ISO 14229 UDS `0x19` across powertrain + ABS/VSA, SRS/Airbag, EPS, BCM, Gauge, ADAS, and Hybrid modules. Press `ERASE` → `ENTER` to clear codes (parked only).
3. **`WIRELESS`** — Live status for the onboard `ESP32-WROOM-32D` dual Wi-Fi (`Odderon-5310` / `192.168.4.1:35000`) + BLE (`Odderon5310`) `ELM327 v1.5` bridge.
4. **`SERVICE`** — 6-item Pro Diagnostic & Bidirectional Menu (every action shows a red confirmation modal; **`ENTER`** executes, **any other button** cancels):
   1. **Clear All DTCs** (`Mode 04` + `UDS 0x14 FF FF FF`, parked only)
   2. **ECU Soft Reset** (`UDS 0x11 0x03`, parked only — dash may blink)
   3. **Extended Diagnostic Session** (`UDS 0x10 0x03` + `0x3E 0x00` TesterPresent, parked only)
   4. **Read ECU Info** (100% read-only `UDS 0x22` VIN `F190` / SW Version `F189`)
   5. **Pro Write Mode (5-Min Unlock)** (unlocks bidirectional UDS `2E`/`2F`/`31`, Mode `04`, and raw CAN TX over USB SLCAN & Wireless ELM327; parked only)
   6. **CAN Bus Mux** (switches U6 hardware pins between **HS-CAN P6/14 @ 500k** and **MS-CAN P3/11 @ 125k**)
5. **`GRAPH` (Live Oscilloscope + 0–60 Timer + 12V Health)** — 70-sample real-time scrolling waveform (`UP`/`DOWN` cycles Speed, RPM, HV SOC, 12V Bus, Throttle, Coolant), automatic **0–30 / 0–60 MPH launch timer** (arms automatically at `0 MPH`), peak MPH & best run tracker, and **12V Battery Min/Max Health** monitor.
6. **`READY` (Smog / I/M Emissions Readiness + Pro Engine Trims)** — Color-coded 8-monitor I/M grid (`MISFIRE`, `FUEL`, `COMP`, `CATALYST`, `EVAP`, `O2 SNS`, `O2 HTR`, `EGR/VVT` shown as `RDY` / `INC` / `N/A`) with overall `SMOG READY` verdict, plus live **Engine Load**, **STFT**, **LTFT**, and **Intake Air Temp**.

---

## 5. Safety Interlocks

- **Always Boots `READ-ONLY`:** Power-cycling or unplugging always returns the 5310 to strict read-only mode (`READ-ONLY` badge in header).
- **No Remote Unlock:** Write/control commands over USB-C, Wi-Fi, or BLE are physically blocked until you manually unlock `PRO WRITE MODE` on the 5310's front buttons.
- **Parked-Only Guard:** Write/reset actions are denied if speed > `0 km/h`, and `PRO WRITE` **immediately auto-locks** if the vehicle starts moving.
- **5-Minute Auto-Lock & Instant Panic Lock:** `PRO WRITE` automatically locks after 5 minutes, or press the top-left **`ERASE`** button at any moment to lock immediately.

---

## 6. Host Linux CLI Quick Reference

```bash
# Hardware & bridge status
innova-bridge can-status

# Live telemetry snapshot, streaming (JSONL / MQTT), and ANSI Live Dashboard TUI
innova-bridge can-obd --pids 0C,0D,05,5B,42,2F,11
innova-bridge can-stream --interval 0.5 --jsonl captures/drive.jsonl
innova-bridge --mqtt-broker 127.0.0.1 can-stream
innova-bridge can-live-tui

# Diagnostics: All-System DTCs, Smog Readiness, Freeze Frame, VIN, ECU Identity, 12V Test
innova-bridge can-scan-all                 # Add --std11 for 11-bit cars, --mscan --bitrate 125000 for Ford/Mazda MS-CAN
innova-bridge can-readiness                # Full I/M smog monitors + distance since clear
innova-bridge can-freeze-frame             # Mode 02 snapshot from fault trigger
innova-bridge can-ecu-info                 # Read-only UDS 0x22 VIN / part / SW / HW numbers
innova-bridge can-battery-test --duration 10

# Passive hardware Listen-Only CAN sniffing & Linux SocketCAN
innova-bridge can-sniff --duration 5
sudo slcand -o -c -s6 /dev/ttyACM0 can0 && sudo ip link set up can0 && candump can0

# Bidirectional UDS (supports single & multi-frame ISO-TP TX up to 64 bytes)
innova-bridge can-uds 18DA10F1 22F190                        # Read-only: works anytime
innova-bridge can-uds 18DA10F1 1003 --i-understand-risks     # Write/Control: requires 5310 Pro Unlock

# Switch built-in screen remotely
innova-bridge can-view cluster|monitor|dtcs|wireless|service|graph|readiness
```

---

## 7. Firmware Update & Recovery (Case Stays Closed)

- **Normal OTA Update (~0.4s over USB-C):**
  ```bash
  cd ~/Projects/odderon-innova-bridge/firmware/stm32f427_odderon_can && make flash
  ```
- **Unbrickable Hardware Recovery:** Hold **any front button** (`ENTER`, `UP`, `DOWN`, `ERASE`, `FF/DTC`, or `LINK`) while plugging in USB-C. The immutable Sector-0 bootloader (`0x08000000`) opens `/dev/ttyACM0` directly ready for `make flash`.
