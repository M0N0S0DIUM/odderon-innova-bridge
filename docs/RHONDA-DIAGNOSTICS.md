# Rhonda diagnostic audit and commissioning

The baseline behavior below describes the V0102 milestone. See the [v1.1 diagnostic core](DIAGNOSTIC-CORE-V1.1.md) for the current transport, simulator, embedded capacity, and validation procedure.

Vehicle scope is the US-market 2024 Honda Accord EX-L Hybrid. The default profile is a partial inventory of modules and candidate diagnostic routes. The only physical pair enabled by default is the powertrain/emissions endpoint previously seen on this car. Services attempted on that pair still need qualification.

## Why the SRS fault could disappear

There is no attributable saved SRS request/reply trace, exact DTC, or reference scan from the original incident in the examined evidence. The established cause of the misleading result is that the old UI could say **ALL CLEAR** when an emissions ECU reported MIL status and the enhanced scan yielded no decoded records. On the host, a negative response, an empty positive DTC list, and an unsupported format could each produce an empty list. Silent modules were omitted entirely. Those results gave no way to determine whether the SRS ECU had been asked or had responded.

The leading explanation for the missed fault is that the scanner never completed a correctly addressed and supported SRS DTC transaction. Its physical addresses came from generic hardcoded tables without Rhonda SRS evidence. Other credible contributors are the 22 ms standalone and 60 ms host physical timeouts, the failure to extend for NRC 0x78, and the fixed 0x8F status mask. That mask omits the test-not-completed-since-clear, failed-since-clear, and test-not-completed-this-cycle bits. An 11-bit SRS reply outside 0x7E8–0x7EF could arrive without receiving any flow control from the old host. The standalone helper assumed RX minus eight even for non-emissions 11-bit responses. These failure modes are demonstrated in code or replay. Which ones happened on the vehicle remains unknown.

## Baseline and implementation

OdderonLab started clean on `investigation/bounded-battery-reads` at `c93fff0`. Its history includes the two Satellite firmware edits as `a4a1441`, subsequent V0101 diagnostic hold, and newer host battery and passive capture work. Use the desktop branch for this development. The last bench log established SLCAN `V0101` and `N5310` on the modified scanner, with a verified application CRC and successful USB-only hold/reconnect checks. The scanner and Nucleo were absent from the desktop's USB inventory during this work. Satellite enumerated the custom VID/PID with USB device descriptor `bcdDevice=0100`. That descriptor does not resolve the currently running application command version. The port was left unopened. See [the bounded battery deployment notes](BOUNDED-BATTERY.md).

| Path | Original behavior | Current behavior |
| --- | --- | --- |
| `can-scan-all` | One selected CAN ID width for functional OBD and UDS. Fixed 16 addresses per width, unqualified 11-bit +8 assumptions in intended routes, broad positive/negative SID matching, 0x8F status mask, aggregated summaries and 60 ms physical waits. | Functional OBD with explicit responders, followed by evidence-backed physical pairs from a profile. Uses `19 01 FF` to establish format and count, then `19 02 FF` for records. Configurable physical `22` identity reads. |
| Host ISO-TP | Legacy host helper keyed in-progress data by numeric ID only, inferred flow control only for 11-bit emissions and broad 29-bit `18DAxxxx`, and aborted the transaction on sequence errors in any responder. | CAN ID width and RX address are part of the responder identity. Explicit physical pairs supply flow control. Standard functional routes use only known emissions response ranges. Interleaved replies have separate sequencing, length, block control and timeouts. Default reply window is 450 ms, in-progress transfer has a 350 ms interframe window, and pending or multiframe transactions have a 3-second hard limit. |
| ECU identity | `can-ecu-info` broadcasts six common DIDs functionally, waits 220 ms per DID, and reports only positive decoded entries. `can-discover-deep` includes broad experimental PID/DID discovery and physical guesses. | The guarded profile scan issues directed identity reads and retains positive and negative raw replies. Its Rhonda profile includes F181 and F112, informed by Honda firmware query definitions. The separate legacy identity and deep commands retain their old coverage semantics. |
| Standalone | Mode 01 PID 01 selected one ID width; on any CAN activity it scanned generic physical tables with 22 ms per address. Negative replies could increment the module tally. A nested CF loop discarded traffic from other responders and could truncate a large message to 64 bytes. | Classic CAN responses assembled independently, with DLC, sequence and completion checks. Standalone accepts standard OBD response envelopes, tries UDS only on observed Mode 01 endpoints, and labels coverage partial. Negative, malformed and absent DTC replies cannot produce the zero-DTC headline. Capacity remains six simultaneous replies for functional OBD, 64 bytes per response, and the existing bounded DTC display. Use the host for longer and manufacturer-specific routes. |
| Inspection report | Legacy scan could return empty fault results despite incomplete coverage. | Labelled as a partial assessment. Its legacy DTC pass now uses emissions services and records per-mode outcomes. |

The scan retains the three-byte UDS DTC, raw status byte, availability mask, and requested/effective mask. Availability controls which bit flags can be reported. An unsupported bit is represented as unknown. SAE family codes and the failure-type suffix are formatted only when `19 01` reports SAE J2012 format 00 or 04. Other formats are retained as raw DTC numbers. The host distinguishes DTCs present, no DTCs returned for the requested criteria, unsupported, rejected, timed out, untested, access restricted and communication error. NRC 0x78 is intermediate, and history is retained when the final reply arrives. SRS-specific Honda text and failure-type interpretation require 2024 source or reference data. The standalone display uses the existing SAE-format formatter and lookup for the restricted OBD-endpoint scan. [UDS service layouts and DTC format identifiers](https://uds.readthedocs.io/en/stable/pages/knowledge_base/service.html).

## Honda architecture and coverage

Honda's i-HDS is the factory-authorized diagnostic reference. Honda's 2023 CAN gateway bulletins demonstrate all-DTC scanning and gateway diagnosis. A 2023–25 Accord Hybrid Tech Line article confirms the CGW and audio unit in this generation. The service index for the 2024 EX-L Hybrid lists specific SRS, CAN gateway, ABS/VSA, HVAC and other procedures. Its search-visible index separates Hybrid and non-Hybrid. A freely indexed DLC troubleshooting page attributed to a 2023 trim actually embeds 2018–22 content, so its K/L-line references are unsuitable for Rhonda. The exact 2024 US Hybrid DLC connector terminal view, internal gateway routing policy and SRS on-wire address/service pair remain unavailable in the reviewed sources. [Honda i-HDS](https://techinfo.honda.com/Rjanisis/pubs/web/RJAAI001_J2534.htm) · [Honda CGW bulletin 23-043](https://static.nhtsa.gov/odi/tsbs/2023/MC-10237040-0001.pdf) · [2023–25 Accord Hybrid CGW/Audio](https://static.nhtsa.gov/odi/tsbs/2025/MC-11021951-0001.pdf) · [2024 EX-L Hybrid service index](https://lemon-manuals.la/Honda/2024/Accord%20Hybrid%20EX-L/Repair%20and%20Diagnosis/).

On Rhonda, the scanner and archived peripheral snapshot establish 500 kbit/s classic diagnostic CAN on pins 6/14 and a 29-bit normal-fixed reply from 0x18DAF110. The standard 29-bit emissions broadcast is 0x18DB33F1, and 0x18DA10F1 is the paired physical request/flow-control destination for tester address F1. Standard 11-bit emissions uses 0x7DF and the 0x7E0–0x7E7/0x7E8–0x7EF physical pairs. Explicit non-emissions 11-bit pairs are supported by the host without assuming +8. An 11-bit arbitration ID and ISO-TP extended addressing are independent properties. The latter introduces an address byte and is outside the current scanner profile transport, along with mixed addressing, CAN FD and gateway-specific tunnelling. [Linux ISO-TP](https://www.kernel.org/doc/html/latest/networking/iso15765-2.html).

### Coverage matrix

Dealer diagnostic categories indicate that a system exists or is supported by service information. Fitment/submodule boundaries and open DLC routing may still depend on trim, gateway, or ignition. An em dash indicates that the exact route is unavailable in the reviewed evidence. An address marked candidate is stored with probing disabled.

| Vehicle module/system | Expected diagnostic path or evidence | Request → response | Service / implementation | Validation |
| --- | --- | --- | --- | --- |
| Powertrain / emissions | DLC HS-CAN 6/14 | DB33 functional; 18DA10F1 → 18DAF110 physical | SAE modes and directed UDS capability/identity probes enabled | Historical CAN OBD and FC; UDS pending |
| SRS | i-HDS restraint DTC index for exact model/trim | — | DTC formatting and outcomes implemented for ISO-TP fixture; no built-in SRS probe | Synthetic multi-frame B-code fixture; incident not reproduced |
| Occupant detection / passenger weight | SRS system/data; separate endpoint unknown | — | Inventory | No scan |
| ABS / VSA | i-HDS VSA diagnostics | — | Inventory | No scan |
| EPS | i-HDS EPS diagnostics | — | Inventory | No scan |
| BCM | i-HDS BCM diagnostics | — | Inventory | No scan |
| Door multiplex | i-HDS door multiplex diagnostics | — | Inventory | No scan |
| Keyless / immobilizer | Service index, independent endpoint unknown | — | Inventory | No scan |
| HVAC | 2024 Hybrid HVAC diagnostics | — | Inventory | No scan |
| CAN gateway | Honda bulletin i-HDS CGW menu/diagnostics | — | Inventory | No scan |
| Gauge control / meter | i-HDS; openDBC Honda extra ECU and OBDb fuel sender data | 18DA60F1 → 18DAF160 candidate | OBDb flags fuel level DID 7029 in the 2024 summary; profile entry disabled | Route and data layout unverified on Rhonda |
| Forward radar | CAN firmware-query fingerprint | 18DAB0F1 → 18DAF1B0 candidate | F181 identity reference; profile entry disabled | openDBC platform fingerprint, not DLC proof |
| Forward camera | CAN firmware-query fingerprint | 18DAB5F1 → 18DAF1B5 candidate | F181 identity reference; profile entry disabled | openDBC platform fingerprint, not DLC proof |
| Blind spot | i-HDS driver assistance diagnostics | — | Inventory | No scan |
| Acoustic vehicle alerting | i-HDS AVAS diagnostics | — | Inventory | No scan |
| HV battery ECU | Honda US emergency response guide; generic Honda Europe e:HEV read route, OBDb SOC source 01 | 18DA01F1 → 18DAF101 candidate | Generic Honda 202A state-of-energy-health sample; standard SOC/pack PIDs support-gated | External evidence only; 2024 US definitions unqualified |
| Hybrid motor / generator | 2024 hybrid service index | — | Proprietary telemetry research only | No scan |
| Inverter / power control unit | Honda US hybrid service/response literature | — | Proprietary telemetry research only | No scan |
| Audio / infotainment | Honda 2023–25 Tech Line (audio/CGW) | — | Inventory | No scan |
| Unidentified OBD source 07 | OBDb 2024 SOC replies | 18DA07F1 → 18DAF107 candidate | Functional emissions source; physical profile probe disabled | External functional fixture only |

[2023–25 Honda Accord Hybrid emergency response guide](https://techinfo.honda.com/rjanisis/pubs/web/2023-2025-Accord_Hybrid_ERG.pdf) · [Accord 11G firmware-query fingerprints](https://github.com/commaai/opendbc/blob/master/opendbc/car/honda/fingerprints.py) · [Honda query and bus definitions](https://github.com/commaai/opendbc/blob/master/opendbc/car/honda/values.py) · [2024 OBDb command support](https://github.com/OBDb/Honda-Accord-Hybrid/blob/main/tests/test_cases/2024/command_support.yaml).

### Hybrid telemetry

| Signal | Evidence and qualification |
| --- | --- |
| Reported SOC | Standard 015B external fixtures include emitters 01, 07 and 10. Sample only when each ECU advertises it. Reported SOC is distinct from battery state of health and displayed SOC may be scaled differently. |
| Pack voltage/current and charge state | 019A in OBDb 2024 support inventory. Use the support bitmap and constituent flags, preserving unreported values as null. No calibrated Rhonda pack values or confirmed current polarity. |
| Battery temperatures | Standard 01B7 optionally reports minima, maxima, average, and thermal fields when advertised. OBDb lists Honda 202C module temperatures as needing model-year verification. No individual sensor mapping established. |
| Individual cell voltages | No qualified 2024 raw response/layout. Pack voltage and cell SOC extrema give no individual voltage measurements. |
| State of health | Honda Europe documents a long SOCE read via manufacturer functional target 18DBEFF1, DID 202A, and physical FC to 18DA01F1 on the generic 2023-on e:HEV platform. Applicability to US 2024 needs qualification. The current hold whitelist admits 18DB33F1 plus normal-fixed physical requests, not 18DBEFF1. No live health probe was enabled. |
| Inverter, traction motor, generator | OBDb lists manufacturer candidates including DID 2001 with uncertain generation coverage. Leave scaling and routing unqualified until exact-vehicle evidence is available. |
| ECU supply voltage | Optional standard PID 0142 is the ECU's supply report. Battery-terminal measurement needs independent instrumentation. |

Existing passive analysis found no qualified battery decoder in the installed SunnyPilot/openDBC definitions and no matching battery diagnostic data in the examined captures. Harness-visible firmware responses and CAN FD mappings do not establish DLC access. OBDb data is CC BY-SA 4.0. This change references the databases without vendoring their signal tables or replay captures. The repository asks users working with its data to contact support@clutch.engineering and join its Pelican Discord, particularly before a product ships. [OBDb project and notice](https://github.com/OBDb/Honda-Accord-Hybrid) · [2024 SOC examples](https://github.com/OBDb/Honda-Accord-Hybrid/blob/main/tests/test_cases/2024/commands/DB33.015B.yaml) · [Honda Europe generic SOCE read](https://www.techinfo.honda-eu.com/sites/default/files/2024-08/ehevbms_en_001.pdf).

## Hardware and bench boundaries

The SPI1 stock capture shows 16-bit address/data writes for the CARMD 52-1001-L. The documented HS-CAN register sequence agrees with the pin continuity, bidirectional probe results, live STM32 CAN1 snapshot and 29-bit emissions capture. The stock trace's apparent 7/15 mux selection is evidence of a K/L-line configuration attempt. The capture does not establish an end-to-end K-line exchange or Rhonda DLC population beyond the verified CAN pair and the scanner's vehicle power path. The populated pins are on the scanner side. Verify vehicle ground/power and any other terminals against the exact wiring sheet and a visual connector check. [Scanner pin map](STM32F427_HARDWARE_MAP.md).

| Interface | Scanner implementation and evidence |
| --- | --- |
| 6/14 HS-CAN | Physical TX/RX and actual 500 kbit/s vehicle OBD established in archived tests. Current application is classic bxCAN. |
| 3/11 auxiliary CAN | Mux sequence and 125 kbit/s firmware option exist. A qualified bidirectional electrical test and Rhonda applicability are missing. |
| 7/15 K/L-line | Stock SPI mux evidence. No custom KWP/ISO 9141 client or validated transceiver timing. |
| 2/10 J1850 | Documented mux inference. No qualified signaling or firmware protocol implementation. |
| Other routed scanner pins | Routing alone establishes PCB connectivity. No qualified transceiver mode or Rhonda route. |
| CAN FD / Ethernet | STM32F427 bxCAN does not implement FD. No verified DoIP/Automotive Ethernet path through this ASIC/firmware. Honda's CGW internal Ethernet mention does not prove DLC Ethernet. |

Stock USB HID/BLE probe logs document VCI envelopes and selected live generic readings. Unknown commands and no-response captures are protocol clues. They do not validate enhanced module discovery. No powered ASIC, alternate-pin or scanner-head bench run was possible from OdderonLab in this turn. For an isolated follow-up, connect the 5310 plus the known Nucleo fixture on the desktop and use a separately powered, correctly terminated two-node CAN bus for identical 6/14 control and 3/11 comparisons. Capture the SPI register snapshot, logic-level RX/TX and connector-side differential waveforms, then record error counters and acknowledgments. Keep experimental single-wire interfaces disconnected from the car and qualify voltage levels and direction separately before running protocol loops.

J2534 CAN/ISO15765 read-only subset is technically plausible with a host library, a Windows registered DLL, timestamps, RX filters and explicit flow-control/filter mappings. Generic i-HDS compatibility requires the Honda-documented J2534-1/-2 requirements, protocol/channel coverage and conformance tests; the existing CDC/SLCAN firmware is not a J2534 device. A pass-through that allows arbitrary writes, periodic traffic or pin-voltage programming is outside this diagnostic scope. [Honda supported VCI requirements](https://techinfo.honda.com/Rjanisis/pubs/web/RJAAI001_J2534.htm) · [OpenPort open-source J2534 example](https://github.com/bisak/openport-j2534).

## Reproduce offline

```bash
python -m pytest -q
make -C firmware/stm32f427_odderon_can
innova-bridge can-scan-all --profile tests/fixtures/srs_profile.json \
  --replay tests/fixtures/srs_replay.json --output /tmp/rhonda-srs-replay.jsonl
```

The replay profile has fictional addresses and is hard-gated to replay. It presents B0001-13 after a response-pending NRC, a second code carried only by the failed-since-clear bit excluded by the old mask, a mismatched address, and two simultaneous standard OBD responders. Host tests cover interleaved first/consecutive frames, partial responses, sequence wrap, flow-control blocks, timeout, unsupported/rejected/restricted services and requests that must never reach transport. Native C uses mock CAN registers to test the actual standalone receiver, including interleaved frames, a truncated message and traffic to the wrong tester. The recovery and wireless code paths were not exercised on hardware.

The CLI writes a new 0600 JSONL receipt. It includes profile provenance, raw diagnostic frames/payloads, local timestamps, and the inventory. Use a profile entry with a sourced TX/RX pair and `probe: true` only after establishing a usable route. Optional `did_signals` records specify module, hexadecimal DID, compatible `model_years`, exact data `length`, byte `offset` and `width`, `byteorder`, `signed`, `scale`, `bias`, `unit`, evidence and `enabled`. Offsets begin after the positive response's SID and DID bytes. Standard battery scaling uses the existing support-aware decoder. The CLI polls zero to three times per selected signal, at least one second apart globally, with a 48-request budget and a 75-second scheduling deadline. The live path requires fresh operator confirmation, zero-speed evidence, exclusive USB, diagnostic hold, read-only CAN status and verified close. Under hold, it issues no write, reset, security, session or clear service.

## Physical commissioning sequence

1. Locate the original scan report, photo, exact SRS code or trace if retained. Obtain the US 2024 EX-L Hybrid DLC wiring and network diagrams through Honda service information. Obtain a compatible i-HDS VCI for the comparison or an existing known-good independent scan report with module result and raw addressing if available.
2. Connect the scanner and the known Nucleo fixture to OdderonLab with the scanner disconnected from the car. Give separate explicit approval before flashing. First verify identity, current application version, the prior rollback image and the recovery bootloader entry path. After authorized flashing, validate USB/hold/link loss, standalone LCD and DTC behavior, and existing wireless, logging and SocketCAN paths on the bench. Replay a realistic response set on isolated CAN before vehicle work.
3. Resolve connector ownership and the Comma connection. For a separately authorized vehicle test, confirm Park, parking brake, ignition state, ventilation if READY, and stationary conditions. Compare a read-only i-HDS SRS scan against the Innova without inducing or clearing any fault. If the original code is gone, preserve the reference result and qualify response coverage separately from fault reproduction. Obtain a passive DLC trace of the authorized reference read if feasible. Qualify any advanced route and service before enabling it in the profile.

The live command for a later commissioning run is `innova-bridge can-scan-all --confirmation CONFIRMATION.json --port DEVICE --output NEW.jsonl`; append `--samples 1` only when telemetry is included in the authorization. The operator confirmation file needs `authorize_diagnostic_scan: true`, `park: true`, `parking_brake: true`, `ignition: "ON_NOT_READY"` or `"READY"`, and a numeric `confirmed_epoch` a maximum of five minutes old. READY additionally needs `well_ventilated: true`. The report may contain the VIN and stays local. Perform the USB-only preflight documented in [BOUNDED-BATTERY.md](BOUNDED-BATTERY.md) before connecting to the DLC.
