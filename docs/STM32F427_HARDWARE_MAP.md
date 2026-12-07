# Innova 5310 (`STM32F427ZIT6`) Verified Hardware & Register Map

All findings below were captured directly from physical hardware (PCB silkscreen `3100RS_3150RS_5310_5410_5034_REVC`) via visual teardown and strictly read-only SWD peripheral inspection through `tools/nucleo_g491_swd_probe`.

## 1. Silicon & Protection State
- **Main MCU (`U3`):** `STM32F427ZIT6` (LQFP144, laser-marked `0x3E0 / 52-0085 / V18.04.11`)
- **SWD Identity:** `DPIDR = 0x2BA01477`, `APIDR = 0x24770011`, `DBGMCU_IDCODE = 0x20036419` (`DEV_ID = 0x419`, Rev 3)
- **Read-Out Protection (`FLASH_OPTCR = 0x0FFF55ED`):** **`RDP = 0x55` (RDP Level 1)**
  - Internal Flash (`0x08000000`) and System Memory (`0x1FFFxxxx`) return AHB FAULT (`ack=4`) over SWD.
  - Not RDP Level 2 (`0xCC`): chip **is** reprogrammable via SWD (`RDP 1 -> 0` mass erase), though unlocking permanently erases stock Innova firmware.
  - Sector write-protect bits (`nWRP`): `0x0FFF` (Bank 1) / `0x0FFF` (Bank 2) — all sectors unprotected.

## 2. SWD Debug Header (`J5`, 6-pin unpopulated through-hole)
| `J5` Pin | Signal | `U3` (`STM32F427ZIT6`) Pin |
| --- | --- | --- |
| 1 (square) | `3V3` | VDD rail |
| 2 | `SWDIO` | `PA13` (pin 105) |
| 3 | `SWCLK` | `PA14` (pin 109) |
| 6 | `GND` | VSS / GND |

## 3. Verified Clock Tree & Peripheral Map (USB PC-Link Mode Baseline)
- **HSE Crystal (`Y2`):** `H8.000MA2` (**`8.000 MHz`**)
- **`RCC_PLLCFGR = 0x07405408`, `RCC_CFGR = 0x0000940A`:**
  - `PLLM = 8`, `PLLN = 336`, `PLLP = 2`, `PLLQ = 7`
  - `SYSCLK = 168 MHz`, `APB1 = 42 MHz`, `APB2 = 84 MHz`, `USB = 48.000 MHz`
- **USB-C Port (`JTYPEC`):** **`PB14` (`OTG_HS_DM`, AF12) & `PB15` (`OTG_HS_DP`, AF12)** — uses `USB_OTG_HS` with internal Full-Speed PHY (not `PA11/PA12` `OTG_FS`, which is why ST's ROM USB DFU bootloader does not enumerate on USB-C).
- **Wireless Module (`BT2`, `ESP32-WROOM-32D`):**
  - **`USART6`** on `PG14` (TX, AF8) & `PG9` (RX, AF8) @ `115200` baud (`BRR = 0x02D9` at 84 MHz APB2).
  - **`PG2` (`OUT`) = `ESP32_EN`** (active-high enable / reset).
  - Runs Espressif **`ESP-AT v1.1.3.0`** (`SDK v3.0.7`) out of the box with both **Wi-Fi SoftAP + TCP (`AT+CWMODE=2`, `AT+CWSAP`, `AT+CIPSERVER=1,35000`)** AND **BLE GATT Server (`AT+BLEINIT=2`, Service `0xFFE0`: `0xFFE4` Notify char 1, `0xFFE9` Write char 2)** — used by `odderon-5310-can-0.6` to serve a strictly read-only **standard `ELM327 v1.5` interface** over both Wi-Fi and Bluetooth LE simultaneously!
- **OBD-II Front-End ASIC (`U6`, `CARMD 52-1001-L`, QFN-56):**
  - All 12 active OBD-II lines from connector `P2` route via `100 Ω` series resistors + TVS diodes (`R41–R49, R69–R73, D3–D15`) directly into `U6`. There is no separate 8-pin CAN transceiver IC.
  - **`SPI1`** is configured as **16-bit Master, Mode 0 (`CR1 = 0x0B64`, 2.625 MHz)** on:
    - **`PB3` (`SPI1_SCK`, AF5)** → **`TP21`**
    - **`PA7` (`SPI1_MOSI`, AF5)** → **`TP20`**
    - **`PA6` (`SPI1_MISO`, AF5)** → **`TP19`**
    - **`PE3` (`SPI1_CS`, active-low GPIO OUT, pin 3)** → **`TP18`**
  - **Decoded `CARMD 52-1001-L` HS-CAN (OBD-II pins 6 & 14) SPI1 protocol** (`evidence/5310_u6_spi1_12v_capture.txt`, verified bidirectionally on physical OBD-II pins 6 & 14 with Nucleo-G491RE):
    - 16-bit SPI Mode 0 (`CPOL=0, CPHA=0`), active-low `PE3` (`CS`), format **`[R/W:1][ADDR:7][DATA:8]`** (`0x8000` = Read, `0x0000` = Write; MISO returns `0x00xx` / `0xFFxx`).
    - **Crosspoint Pin-Mux Architecture (verified live on pins 6 & 14):**
      - `r00[3:0]` = Mux A OBD-II pin select (`0x1`=Pin 2 J1850+, **`0x3`=Pin 6 HS-CANH**, `0x4`=Pin 7 K-Line).
      - `r01[3:0]` = Mux B OBD-II pin select (`0x7`=Pin 10 J1850-, **`0xB`=Pin 14 HS-CANL**, `0xC`=Pin 15 L-Line).
      - `r07=0x80` = Soft reset (`r00=0x0F, r01=0x0F, r02=0x03, r03=0x00, r04=0x00, r05=0x20, r06=0x01`).
      - `r06=0x02` = Enable HS-CAN transceiver RX/TX path (`bit 1`=RX enable, `bit 0`=TX disable/standby).
    - **Exact verified HS-CAN enable sequence (stock Burst #4, OBD-II Pins 6 & 14):**
      - `r07=0x80->0x00`, `r06=0x00->0x02`, `r00=0x8F->0x9F->0x93`, `r01=0x1F->0x1B`.
      - *(Note: stock Burst #0 `r00=0xB4, r01=0x1C, r02=0x64, r03=0x04, r04=0x04` routes OBD-II Pins 7 & 15 for ISO 9141 / KWP2000 K-Line + L-Line, NOT HS-CAN!)*
    - Verified live on physical OBD-II plug pins 6 (`CANH`) & 14 (`CANL`):
      - Idle recessive: `CANH ≈ 2.5V`, `CANL ≈ 2.5V`; `PA12=0` dominant drives `CANH ≈ 3.5V`, `CANL ≈ 1.5V` (`PU=0`) directly on pins 6 & 14.
      - External `+3.3V` differential dominant on pins 6 & 14 drives `PA11` (`CAN1_RX`) `1 -> 0` and triggers real `CAN1` Listen-Only RX activity (`REC` increments); inverted `-3.3V` leaves `PA11=1`.
  - **`CAN1`** (verified live in 2024 Honda Accord, `evidence/5310_car_periph_snapshot.json`):
    - **`PA11` (`AF9`) = `CAN1_RX`**, **`PA12` (`AF9`) = `CAN1_TX`** (completely independent of USB-C `PB14/PB15`!)
    - **`CAN1_BTR = 0x00380005`** → **`500,000 bps`** (`BRP=6, TS1=9, TS2=4, SJW=1` @ `42 MHz` APB1)
    - Live Accord 29-bit OBD-II frames verified in hardware mailboxes with zero errors (`ESR = 0x00000000`, `TEC=0, REC=0`): `TX0 0x18DA10F1 3000000000000000`, `RX0 0x18DAF110 2600000684053f00`.
  - **Only 9 GPIO outputs exist on the entire MCU in OBD-II mode:** `PC6=0, PD3=1, PE3=1, PF13=0, PF14=1, PG2=1, PG3=1, PG12=0, PG13=1`.
- **External NAND (`U5`, Micron `29F2G08ABAEA` 256 MB) & 320×240 Color TFT LCD:**
  - Shared 8-bit 8080 parallel bus on `FMC` (`AF12`): `D0..D7` = `PD14, PD15, PD0, PD1, PE7, PE8, PE9, PE10`; `NOE (/RD)` = `PD4`; `NWE (/WR)` = `PD5`.
  - NAND `U5` uses `PD7` (`FMC_NCE2`, kept HIGH when using LCD) + `PD11`/`PD12` (`CLE`/`ALE`).
  - **TFT LCD** uses **`PG10` (`FMC_NE3`, Bank 1 Subbank 3 @ `0x68000000`)** and **`PF0` (`FMC_A0` = `RS` / `D/C`: Command `0x68000000`, Data `0x68000001`)**.
  - Verified live controller identity: MIPI-DCS 320×240 RGB565 (`RDID1=0xE3`, `RDDPM=0x9C` when ON, `RDDCOLMOD=0x05`, **`MADCTL=0xA0`** = upright landscape RGB left-to-right).
  - **LCD Hardware Reset (`/RST`):** **`PD3`** (active-low).
  - **LCD Backlight:** `PF7` (`TIM11_CH1` / `Q1` AO2300 MOSFET, active-high; `0` = true hardware backlight OFF).
- **Front-Panel Status LEDs (all active-low: `0` = ON, `1` = OFF):**
  - **Left LED (Green):** **`PG12`**
  - **Middle LED (Yellow):** **`PG13`**
  - **Right LED (Red):** **`PF14`**
- **All 9 Front-Panel Buttons (active-low with internal `PU`) & Piezo Buzzer:**
  - `PF2` = Red **ERASE** (safety-locked in Odderon firmware → Buzzer Mute toggle)
  - `PD13` = **S** (System / Wireless View)
  - `PF3` = **FF / DTC** (DTC & Readiness Scan View)
  - `PF5` = **UP ▲** (Previous View)
  - `PF1` = **ENTER ↵** (Refresh / Rescan DTCs)
  - `PF4` = **DOWN ▼** (Next View)
  - `PF6` = **LINK / POWER** (Toggle ESP32 Wi-Fi + BLE ON/OFF)
  - `PG0` = **M** (CAN/SLCAN Monitor View)
  - `PF15` = **LD** (Odderon Hybrid Cluster View)
  - Magnetic Buzzer: `PF13` (`Q2` 2N7002 N-channel MOSFET + `D2` flyback diode, active-high, idles LOW).
  - *(Holding any of `PF1..PF6` at USB plug-in forces the Sector-0 USB-C recovery bootloader.)*
- **Other AF pins configured at boot:** `USART1` (`PA9/PA10` AF7), `UART4` (`PA0/PA1` AF8).
