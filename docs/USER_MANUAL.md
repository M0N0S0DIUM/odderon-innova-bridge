# Odderon 5310 Pro Diagnostic & Telemetry Tool — User Manual (`v1.0`)

> Repurposed **Innova 5310 CarScan Inspector** running clean-room open-source **Odderon Lab `v1.0`** firmware (`STM32F427ZIT6` + `CARMD 52-1001-L` + `ESP32-WROOM-32D`).
> Compatible with **2008+ CAN OBD-II vehicles** (`500k` / `250k` / `125k`, `11-bit` & `29-bit`, HS-CAN pins 6/14 & MS-CAN pins 3/11).

---

## 1. Quick Start

1. **Standalone In-Car:** Plug the OBD-II cable into the vehicle's diagnostic port with ignition **ON** (or engine/hybrid READY). The 5310 automatically detects the vehicle's CAN bitrate and addressing (`500k/250k` x `29-bit/11-bit`), displays live gauges on **`CLUSTER`**, and automatically records 1 Hz telemetry into its **896 KB Bank-2 Flash Black-Box** (~15.9 hours circular ring).
2. **Wireless Phone / Tablet (`ELM327 v1.5`):**
   - **Bluetooth LE:** Connect in *Odderon Vehicle*, *Car Scanner*, *OBD Fusion*, or any BLE ELM327 app to **`Odderon5310`** (GATT Service `0xFFE0`, Notify `0xFFE4`, Write `0xFFE9`).
   - **Wi-Fi SoftAP:** Join Wi-Fi SSID **`Odderon-5310`** (password **`odderon5310`**) and point your OBD app to TCP **`192.168.4.1:35000`**.
3. **USB-C Laptop / Linux Host:** Plug USB-C into a Linux host (`/dev/ttyACM0`, VID:PID `1209:0D53`) for the `innova-bridge` CLI, customer inspection reports, black-box JSONL dumps, native SocketCAN (`slcand`), and 0.5-second OTA firmware updates.

---

## 2. Front-Panel Button Map (All 9 Buttons)

| Button | Position | Primary Action | Context / Secondary Action |
| :--- | :--- | :--- | :--- |
| **`M`** | Middle-Right | **2x4 Tools Menu** (`TOOLS`) | Press again to return to your previous screen (also aborts an active DTC scan) |
| **`LD`** | Bottom-Right | **Cluster** (`1/8`) | Press again to toggle **Graph / 0-60 Timer / 12V Health** (`2/8`) |
| **`FF/DTC`** | Bottom-Left | **All-System DTC Scan** (`3/8`) | Press again to toggle **Smog I/M Readiness & Fuel Trims** (`4/8`) |
| **`S`** | Middle-Left | **Wireless Status** (`6/8`) | Press **`S`** (or **`ENTER`**) again on Wireless to enter **Stealth Mode** (true hardware backlight OFF via `PF7=0`; any button wakes cleanly) |
| **`LINK`** | Top-Right | **Toggle Wi-Fi + BLE Radio** | Powers the ESP32 wireless bridge ON/OFF cleanly |
| **`UP` / `DOWN`** | Top / Bottom Center | Navigate / Page (`1/8`..`8/8`) | Moves cursor in **Tools Menu** & **Pro Service** (with hold-to-repeat), switches live **Graph** channel, scrolls **DTC** list (pages seamlessly at list ends or when `<= 4` codes), or cycles tools |
| **`ENTER`** | Center | Screen Primary Action / Confirm | Opens highlighted tool in **Tools Menu**; toggles **MPH/°F <-> KM/H/°C** across Cluster/Graph/Readiness; zeros counters on **Monitor**; rescans **DTCs**; enters **Stealth** on **Wireless**; resets 0-60 timer on **Graph**; confirms 2-step warning modals |
| **`ERASE`** | Top-Left (Red) | **Panic Lock / Erase / Mute** | If `PRO WRITE` is unlocked -> **immediately locks back to `READ-ONLY`**. On **DTCs** -> 2-step Clear DTCs prompt. On **Black-Box** -> 2-step Wipe Logs prompt. Elsewhere -> toggles magnetic buzzer (`PF13`) **MUTE**. |

---

## 3. Status Indicator LEDs (Top Bezel — Left to Right)

| Condition | Left (Green `PG12`) | Middle (Yellow `PG13`) | Right (Red `PF14`) |
| :--- | :--- | :--- | :--- |
| **Bench / Ready (No Faults)** | Solid ON | OFF | OFF |
| **Live Car — EV / Engine OFF** | Solid ON | OFF | OFF |
| **Live Car — ICE Running / Blend** | OFF | Solid ON | OFF |
| **Live Car — High Load (>75% thr or >=4500 RPM)** | Solid ON | Solid ON | OFF |
| **Scanning / Radio Boot / Pending DTC** | OFF | Solid ON | OFF |
| **MIL ON / Stored DTC / Blocked Write** | OFF | OFF | Solid ON |
| **Thermal (`>=105°C`) or Low 12V (`<11.8V`) Watchdog** | OFF | OFF | Fast Blink + Alert Beep |
| **`PRO WRITE` Unlocked Warning** | OFF | Fast Blink | Solid ON |
| **Stealth Mode (Normal)** | OFF | OFF | OFF (watchdog/Pro alerts still override) |

---

## 4. All 9 Screens (`TOOLS` Menu + `1/8`..`8/8`)

- **`TOOLS` (View 7 — `M` Button):** Visual 2x4 tile launcher with live badges (`FAULTS FOUND!`, `BLE CONNECTED`, `REC ACTIVE`, `PRO UNLOCKED!`).
1. **`1/8 CLUSTER` (View 0):** 6 live cards — **Speed**, **HV Battery SOC (%) + bar**, **Engine RPM / EV Mode**, **Fuel Tank (%) + bar**, **Coolant Temp**, and **12V Bus Voltage + DC-DC status**. Press `ENTER` to toggle **Imperial (MPH/°F)** <-> **Metric (KM/H/°C)** across Cluster, Graph, and Readiness.
2. **`2/8 GRAPH / 0-60` (View 5):** 70-sample real-time scrolling oscilloscope (`UP`/`DOWN` switches Speed, RPM, HV SOC, 12V Bus, Throttle, Coolant), automatic **0-30 / 0-60 MPH launch timer** (arms automatically at `0 MPH`), peak speed & best run tracker, and **12V Battery Min/Max Health**.
3. **`3/8 ALL DTCS` (View 2):** All-System fault scanner combining SAE J1979 Modes `03` (Stored), `07` (Pending), `0A` (Permanent) AND ISO 14229 UDS `0x19` across powertrain + ABS/VSA, SRS/Airbag, EPS, BCM, Gauge, ADAS, and Hybrid modules. Displays **on-device offline SAE + Honda/Acura/Hybrid descriptions** directly on the LCD (no laptop or phone required). Press `ERASE` -> `ENTER` to clear codes (parked only).
4. **`4/8 SMOG READY` (View 6):** Color-coded 8-monitor I/M emissions grid (`MISFIRE`, `FUEL`, `COMP`, `CATALYST`, `EVAP`, `O2 SNS`, `O2 HTR`, `EGR/VVT` as `RDY` / `INC` / `N/A`) with overall `SMOG READY` verdict, plus live **Engine Load**, **STFT**, **LTFT**, and **Intake Air Temp**.
5. **`5/8 CAN MON` (View 1):** Live CAN1 status, bitrate (`500k`/`250k`/`125k`), active U6 pin-mux (`HS P6/14` or `MS P3/11`), U6 ASIC health (`0x0A`), RX/TX/Blocked frame counts, CAN Error Status Register (`ESR`), and live last CAN frame. Press `ENTER` to zero counters.
6. **`6/8 WIRELESS` (View 3):** Live status for the onboard `ESP32-WROOM-32D` dual Wi-Fi (`Odderon-5310` / `192.168.4.1:35000`) + BLE (`Odderon5310`) `ELM327 v1.5` bridge. Press `S` or `ENTER` for **Stealth Mode** (shuts off the physical `PF7` backlight while keeping BLE, Wi-Fi, and Black-Box recording active).
7. **`7/8 BLACK-BOX` (View 8):** Standalone **896 KB internal Bank-2 Flash** circular drive logger (`57,344` records @ 1 Hz = ~15.9 hours; dual-bank read-while-write so logging never stalls execution). Press `ERASE` -> `ENTER` to wipe stored records, or dump to JSONL via `innova-bridge can-blackbox dump`.
8. **`8/8 PRO SERVICE` (View 4):** 6-item Bidirectional & Service Menu (every action shows a red confirmation modal; **`ENTER`** executes, **any other button** cancels):
   1. **Clear All DTCs** (`Mode 04` + `UDS 0x14 FF FF FF`, parked only)
   2. **ECU Soft Reset** (`UDS 0x11 0x03`, parked only — dash may blink)
   3. **Extended Diagnostic Session** (`UDS 0x10 0x03` + `0x3E 0x00` TesterPresent, parked only)
   4. **Read ECU Info** (100% read-only `UDS 0x22` VIN `F190` / SW Version `F189`)
   5. **Pro Write Mode (5-Min Unlock)** (unlocks bidirectional UDS `2E`/`2F`/`31`, Mode `04`, and raw CAN TX over USB SLCAN & Wireless ELM327; parked only)
   6. **CAN Bus Mux** (switches U6 hardware pins between **HS-CAN P6/14 @ 500k** and **MS-CAN P3/11 @ 125k**)

---

## 5. Safety Interlocks

- **Always Boots `READ-ONLY`:** Power-cycling or unplugging always returns the 5310 to strict read-only mode (`READ-ONLY` green header badge).
- **No Remote Unlock:** Write/control commands over USB-C, Wi-Fi, or BLE are physically blocked until you manually unlock `PRO WRITE MODE` on the 5310's front buttons.
- **Fail-Closed Parked Guard:** Write/reset actions require fresh (<= 3 s) live `0 km/h` OBD speed evidence from the vehicle (missing or stale speed fails closed), and `PRO WRITE` **immediately auto-locks** if the vehicle starts moving or speed evidence goes stale.
- **5-Minute Auto-Lock & Instant Panic Lock:** `PRO WRITE` automatically locks after 5 minutes, or press the top-left red **`ERASE`** button at any moment to lock immediately.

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

# Diagnostics: All-System DTCs, Mode 06 Misfires, Smog Readiness, Freeze Frame, Reports, Offline Lookup
innova-bridge can-scan-all                 # Add --std11 for 11-bit cars, --mscan --bitrate 125000 for MS-CAN
innova-bridge can-misfires                 # Mode 06 per-cylinder misfire counts
innova-bridge can-readiness                # Full I/M smog monitors + distance since clear
innova-bridge can-freeze-frame             # Mode 02 snapshot from fault trigger
innova-bridge can-ecu-info                 # Read-only UDS 0x22 VIN / part / SW / HW numbers
innova-bridge can-battery-test --duration 10
innova-bridge can-report --out report.md   # Full customer-ready Markdown diagnostic report
innova-bridge dtc-lookup P0420 P1456 P0A7F # Offline SAE + Honda/Acura DTC lookup

# Standalone 896 KB Bank-2 Black-Box Recorder & Stealth Backlight Control
innova-bridge can-blackbox
innova-bridge can-blackbox --dump
innova-bridge can-blackbox --export drive.jsonl
innova-bridge can-blackbox --clear
innova-bridge can-backlight off|on

# Passive hardware Listen-Only CAN sniffing & Linux SocketCAN
innova-bridge can-sniff --duration 5
sudo slcand -o -c -s6 /dev/ttyACM0 can0 && sudo ip link set up can0 && candump can0

# Bidirectional UDS (supports single & multi-frame ISO-TP TX up to 64 bytes)
innova-bridge can-uds 18DA10F1 22F190                        # Read-only: works anytime
innova-bridge can-uds 18DA10F1 1003 --i-understand-risks     # Write/Control: requires 5310 Pro Unlock

# Switch built-in screen remotely
innova-bridge can-view cluster|graph|dtcs|readiness|monitor|wireless|blackbox|service|menu
```

---

## 7. Firmware Update & Recovery (Case Stays Closed)

- **Normal OTA Update (~0.5s over USB-C):**
  ```bash
  cd ~/Projects/odderon-innova-bridge/firmware/stm32f427_odderon_can && make flash
  ```
- **Hardware Button-Hold Recovery:** Hold **any front button** (`ENTER`, `UP`, `DOWN`, `ERASE`, `FF/DTC`, or `LINK`) while plugging in USB-C. The Sector-0 bootloader (`0x08000000`) opens `/dev/ttyACM0` directly ready for `make flash`. *(Note: `usb_boot_flash.py` validates the 48 KB image limit and vector table before erasing Flash and verifies full CRC32 before booting; cold boot checks app vector bounds rather than a persisted image CRC, so use button-hold recovery if a flash is ever interrupted mid-write.)*
