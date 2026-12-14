# Odderon 5310 v1.1 diagnostic core

## Baseline and scope

GitHub `main` was `dd399396204852f40600fc8945bf1d7f6d4cb8b0` at reconciliation. GitHub and OdderonLab both had `diagnostics/rhonda-2024` at `b24ab22d3e79d2ddd88a2ad863bc642c2880cffa`, thirteen commits ahead of main with main as an ancestor. The v1.1 worktree branches from that revision. The main checkout, the deployed V0102 application, and Satellite's local edits were left in place.

V0102 had already removed the short physical DTC timeouts and guess lists from the primary scans, distinguished many outcomes, and introduced host replay. The remaining work targeted the older deep discovery path and embedded transaction and capacity assumptions. The tools described here operate on classic CAN with short application requests and up to 4,095-byte responses on the host. CAN FD, ISO-TP extended/mixed address bytes, the escaped 32-bit first-frame length, and segmentation of outbound application requests are outside the guarded implementation. Standard physical and functional 11-bit addressing and ISO-TP normal-fixed 29-bit addressing are supported. An explicit 11-bit TX/RX pair can be unrelated to the emissions +8 convention.

## Transaction and coverage contract

- The host and embedded receivers keep independent reception, pending, and terminating state for each responder. The default first-response, pending-response, and interframe budgets are 450, 1,500, and 350 ms, with a 6,000 ms hard bound and up to eight pending extensions. Flow control advertises eight consecutive frames per block with 5 ms separation. Each peer is matched by frame width, RX ID and the diagnostic echo. Unrelated functional replies cannot manufacture a valid physical response or receive that transaction's flow control. Timing and block values can be serialized in a vehicle profile and are validated against limits. [Linux ISO-TP](https://www.kernel.org/doc/html/latest/networking/iso15765-2.html)
- `diagnostic_contract.json` defines schema version 1, ordered service outcomes, the eight DTC status bits, timing defaults and embedded capacities. `generate_diagnostic_contract.py` compiles those definitions and enabled physical routes from the same JSON profile the host accepts. Custom firmware build profiles can be selected with `make PROFILE=/absolute/path/profile.json`. Synthetic profiles cannot be compiled into firmware or used for live acquisition.
- Host DTC requests include emissions modes 03, 07 and 0A, and a directed UDS `19 01` count/format plus `19 02` list. The nonzero status mask defaults to FF and can be set in the profile. Use `--catalog` to attempt `19 0A` separately. A supported-code catalog can contain entries with a zero status byte and is never counted as a fault list. Code text is produced for documented SAE formats; unknown UDS formats retain the raw three-byte code. Unavailable bits remain unknown. The original 8F mask included bit 1. The updated SRS fixture exercises bit 5, failed since last clear, which it excluded. [UDS response layouts](https://uds.readthedocs.io/en/stable/pages/knowledge_base/service.html)
- Silence, pending timeout, negative responses, explicit restrictions and malformed transport have separate outcomes. Raw frames and reply payloads remain in the guarded JSONL receipt. Physical rows describe the enabled, positively tested and untested targets. A module can be present with unsupported services. A timeout alone cannot establish that a gateway denies access. The embedded result is smaller. It carries route, status ID, NRC, DTC format and availability mask for each attempted or pre-enumerated UDS route. It remains in RAM until the next scan or reset and can be retrieved with `can-embedded-inventory` using the read-only `~DREST` metadata command.
- `can-discover-deep` uses the same transaction core as `can-scan-all`. It reads documented physical paths even when a fixture has zero emissions discovery replies. It inventories advertised Mode 01 PIDs and reads Mode 09 identity/calibration data and Mode 06 support. Optional extra DIDs are explicitly requested and limited to eight. Results and passive-bus observations are emitted in forms understood by `can-analyze`. Both commands require a simulator, replay or fresh operator confirmation and a private output file. Physical live mode still requires the existing zero-speed SAE OBD preflight, diagnostic hold, and verified close. The guarded acquisitions are bounded to one new request per second, 48 requests and a 75-second scheduling window. Standalone observations do not add speculative profile targets to the pre-existing physical service-mode write list.

## Offline simulator and tests

The virtual vehicle is an in-process CAN interface with virtual time and no access to USB, SocketCAN or a real vehicle. A request schedules first/single frames and each matching CTS releases the next block. It applies separation time and supports stale/wrong-address packets, wrong sequence numbers, dropped CFs, malformed raw frames, delays, negative responses and silence. Trace replay continues to be available for raw request-keyed captures.

```bash
python -m pytest -q
make -C firmware/stm32f427_odderon_can
innova-bridge can-discover-deep --profile tests/fixtures/srs_profile.json \
  --simulate tests/fixtures/srs_scenario.json --catalog --did-ranges E001 \
  --output /tmp/odderon-v11-simulator.jsonl
```

Native C tests compile the production embedded receive and DTC classification code. They exercise exact physical flow-control routing, 11/29-bit distinctions, P2* timeout, interleaved peers, malformed DLC, overflow, flow-control block rollover, sequence wrap, and SRS record attribution. Existing USB hold/authorization tests and host unit tests remain in the suite. Wireless, logging, actual CAN mailbox pacing, and elapsed time against a physical ECU still need hardware qualification.

## Rhonda address evidence

The high-priority inventory remains conservative. These are the relevant rows from the fuller [Rhonda coverage matrix](RHONDA-DIAGNOSTICS.md).

| Module | Evidence and probe decision |
| --- | --- |
| SRS | Exact-model service information identifies SRS diagnostics and B-code families. The user-reported old fault lacks a saved attributable transaction. The synthetic SRS uses an arbitrary explicit 11-bit pair. The built-in car profile leaves the physical address untested. |
| ABS/VSA | The exact-trim manual has hybrid VSA diagnostics. Honda's public Accord i-HDS example identifies the VSA category. The US 2024 DLC TX/RX pair and services are unknown. |
| BCM | The exact-trim communications index documents body control. A module listing does not qualify a direct DLC route or gateway behavior. |
| EPS | Honda specifically lists EPS software for the 2024–26 Accord Hybrid EX-L. That establishes fitment and tool support. A safe diagnostic read path is still unverified. |
| Battery management | OBDb captured standard SOC replies including source 01 on a 2024 Accord Hybrid. Honda Europe documents a 2023-on generic e:HEV SOCE read on a manufacturer functional target, with a long response and tight FC timing. That source does not qualify the US Accord request or authorize widening the firmware allowlist. The physical BMS candidate and proprietary DIDs remain disabled. |
| Powertrain | Archived Rhonda evidence shows standard functional OBD and the 18DA10F1 / 18DAF110 physical pair on 500 kbit/s DLC HS-CAN. This is the enabled profile route. Its UDS enhanced capability still needs a real positive response. |

[2024 EX-L Hybrid service index](https://lemon-manuals.la/Honda/2024/Accord%20Hybrid%20EX-L/Repair%20and%20Diagnosis/) · [Accord i-HDS scan categories](https://static.nhtsa.gov/odi/tsbs/2023/MC-10237950-0001.pdf) · [Honda EPS model and trim bulletin](https://static.nhtsa.gov/odi/tsbs/2026/MC-11040288-0001.pdf) · [Honda e:HEV SOCE procedure](https://www.techinfo.honda-eu.com/sites/default/files/2024-08/ehevbms_en_001.pdf) · [OBDb 2024 SOC fixture](https://github.com/OBDb/Honda-Accord-Hybrid/blob/main/tests/test_cases/2024/commands/DB33.015B.yaml).

## Flash, RAM, and migration

Embedded capacity moved from 64 to 512 bytes per response, six to twelve simultaneous responders, and 24 to 64 DTC entries. Receive buffers reside in bounded static RAM. The existing LCD DTC descriptions were retained in a compact text table indexed by 16-bit offsets. The build emits an ELF, a map and a USB application image. The linker checks the complete application load image, requires the 64-byte vector table at the application base, and reserves at least 4 KiB below the stack ceiling. The binary build runs the existing flasher’s offline stack-pointer, reset-vector and slot-size checks before publishing the output file.

| Region | Address interval, end exclusive | Purpose |
| --- | --- | --- |
| Sector 0 | `0x08000000–0x08004000` | Existing recovery bootloader |
| Sectors 1–3 | `0x08004000–0x08010000` | Existing 48 KiB application and USB CRC/write window |
| Sector 4 | `0x08010000–0x08020000` | Possible 64 KiB extension after independent validation |
| Recording area | `0x08120000–0x08200000` | Seven Bank 2 sectors, 896 KiB, existing 16-byte record format |

The 48 KiB limit is enforced independently by the existing bootloader, flasher and linker. It is a recovery compatibility boundary. The larger diagnostic capacity fits it, so this candidate requires no flash migration. If code later exceeds the slot, a 112 KiB application can occupy sectors 1–4 with the same vector base. First confirm silicon/option bytes and sector occupancy, export and hash recordings, hash rollback images, and qualify a new protocol on a spare board with independent SWD recovery. The candidate bootloader must negotiate slot size explicitly, verify range and CRC, and erase only sectors 1–4. Verify rejection of Sector 0, Bank 2 and malformed ranges before any write, and test forced boot, power loss, retry, and downgrade to the legacy app. Updating Sector 0 itself needs a separate authorization and verified recovery path. No bootloader, sector boundary, flash tool or recording format is changed by v1.1. [STM32F427 reference manual RM0090](https://www.st.com/resource/en/reference_manual/dm00031020-stm32f405-407xx-and-stm32f415-417xx-reference-manual-stmicroelectronics.pdf)

## Wireless and service-interlock audit

| Surface | Finding and current disposition |
| --- | --- |
| Wi-Fi and BLE | Existing AP uses a published shared WPA2 password. The ELM BLE command protocol has no application authentication. A nearby paired or connected client may read diagnostic data, consume scanner resources or change shared ELM settings. Existing connectivity and local LINK toggle are retained. Use USB diagnostic hold when exclusivity is needed. |
| Wireless writes | V0102 could consult the USB-oriented Pro state for wireless payloads and headers. v1.1 keeps TCP/BLE reads available even in Pro, but removes that write inheritance and rejects malformed/truncated hex requests. Exact custom 11-bit reads use ATSH plus ATCRA or an embedded qualified pair. |
| USB and physical service | Boot remains read-only. Existing time-limited Pro, physical confirmation, fresh zero-speed requirement and explicit hold are retained. Speed is vehicle data, not an authenticated gear position signal. Physical service actions, USB raw Pro TX, and recovery remain trusted local operations. Diagnostic tools here do not invoke those write paths. |
| USB hold | Disables radio and internal queries, clears Pro, enforces USB presence and the read-service whitelist, and closes CAN on link loss through existing guard code. V0110 supports the existing guarded battery/passive tools. No powered disconnect or radio retest was performed on V0110. |

## Next physical validation

1. With OBD disconnected, attach the scanner over USB only and export any existing recordings before a separately authorized update. Verify scanner identity, V0102 rollback, and known recovery entry. The current candidate uses the same application-only updater and fits the existing slot.
2. After authorized flashing, confirm the V0110 version and image CRC. On isolated CAN, replay the delayed and interleaved SRS scenarios against the actual controller. Confirm explicit empty/error states on the display and USB receipt, then test diagnostic hold, physical USB link loss, Wi-Fi/BLE read behavior, SocketCAN, and recording export. Leave on-vehicle service actions out of the test.
3. Obtain the exact US 2024 Hybrid DLC/gateway wiring and a recorded i-HDS baseline. With separate stationary authorization, resolve ownership of the occupied DLC, confirm Park, parking brake, ignition and ventilation as applicable, and capture the original SRS code if still present. Where available, save a passive trace of the approved read for address and service evidence. Enable a module in the profile only after its route is established. No faults should be induced or cleared.
