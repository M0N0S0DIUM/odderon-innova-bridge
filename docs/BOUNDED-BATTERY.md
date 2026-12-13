# Bounded parked battery investigation

Authoritative source recovered from Satellite `~/Projects/odderon-innova-bridge`,
HEAD `dd39939`, with two existing firmware changes preserved locally in `a4a1441`.
The stock USB HID documentation does not describe the installed custom application.
`usb_cdc.c` matches VID/PID `1209:0d53`, product and serial descriptors. USB is
115200 8N1 CDC ACM, CR-delimited Lawicel SLCAN. `V`, `N`, `?` are metadata reads;
the live bench unit replied `V0100`, `N5310`, CAN closed, PRO locked, TX=0, ESR=0.
Wireless ELM327 handling is separate. Do not issue ELM AT commands to USB.

`can-status` includes `D` (physical TX pin toggling) and `B` (loopback); neither
belongs in this acquisition. Existing generic `can-obd` does not fully qualify
multi-frame PID 019A. `AT RV` can return a fabricated 12.6 V fallback; use raw PID
0142 instead. Host read-only UDS classification also includes TesterPresent; that
does not authorize using it in this investigation.

Current V0100 source can resume roughly 10 Hz standalone polling after USB loss.
The candidate adds opt-in `~DHOLD` (reply `DIAGNOSTIC_HOLD`, version `V0101`):

- Closes CAN, disables radio, removes PRO authorization and retains a hold until
  power cycle. Reconnect never resumes polling or reopens CAN.
- USB loss/suspend closes CAN. Every raw transmit path checks live USB, the explicit
  USB-handler gate and the read-only diagnostic filter. Internal pollers and service
  actions cannot send while held; automatic CAN retransmission is disabled.
- PHY/loopback, mux, wireless, boot/update and log mutation commands are rejected
  while held. Metadata and explicit read-only CAN operations remain available.

Validation: `make -C firmware/stm32f427_odderon_can` and
`python -m unittest discover -s tests -p test_diagnostic_hold.py -q`. The latter
compiles and executes actual firmware guard functions against fake registers,
covering link loss/reconnect, internal versus host TX, listen-only mode, PRO
override denial, arbitrary IDs and prohibited diagnostic services.

V0101 was deployed on the USB-only bench after explicit owner approval. CRC
`9ed01acf` matched. Hold/radio/write state survived USB data deauthorization and
reauthorization; TX stayed zero and PHY/loopback requests were refused. CAN-open
returned a rejection on this disconnected bench, so active-to-closed hardware
transition remains unverified. Do not bypass the initialization failure; a properly
powered setup must pass before acquisition. Prior project image and candidate passed the
existing flash tool's vector/48 KiB slot validation. Private hashes, metadata replies
and rollback image: `~/Documents/Reports/innova-parked-20261212/` on Lab. Flash only
after owner approval, USB bench only, disconnected from OBD. Existing flasher writes
application sectors 1–3 and checks CRC before boot; recovery bootloader and black-box
flash were retained. For rollback, disconnect OBD first and power cycle to clear hold,
then restore the preserved V0100 application with the existing flasher. Physical
rollback flashing and link-loss behavior remain bench commissioning gates.

Before vehicle access: confirm Park, parking brake and ignition state with operator;
obtain confirmation before any ignition change. Establish occupied-OBD-port routing,
USB continuity and laptop sleep inhibition. No unverified splitter or MCU adapter.
Read support masks before 015B/019A/0142, at no more than one PID query per second,
with bounded ISO-TP flow control, raw replies retained and no retries on error.
`python -m odderon_innova_bridge.bounded_battery` is the narrow acquisition entry
point: a fresh confirmation file is mandatory, with `park`, `parking_brake`,
`ignition` (`ON_NOT_READY` or `READY`) and `confirmed_epoch`. READY also requires
`well_ventilated: true`. It verifies the exact USB device, firmware and hold, uses
at most 11 PID queries over 30 seconds, requires zero-speed evidence, captures raw
replies privately and rejects negative/stale/malformed replies and CAN errors.
It reuses existing ISO-TP logic, adding strict response-address/length checks.

Standard PID 01B7 is a documented optional cell-temperature path; query it only
if the ECU advertises support. Manufacturer-specific temperature reads remain
unqualified and are not attempted. Numeric scaling/support-flag reference:
[OBDb SAEJ1979](https://github.com/OBDb/SAEJ1979/blob/main/signalsets/v3/default.json)
(CC BY-SA 4.0). A supported PID alone does not establish valid individual fields.
Never use session/security/control/reset/clear requests or unlock PRO. Unplug OBD
before USB disconnect/power cycle. Simultaneous Comma recording depends on verified
power/pass-through arrangements; it is not established by the USB bench check.

## Host preflight and completion receipt

Once the operator confirms exclusive ownership and that the scanner is USB-only,
run the bounded entry point with `--confirm-usb-only --port DEVICE --output NEW.jsonl`.
This verifies V0101/N5310, requires a closed interface and zero TX, and arms hold
with wireless off and PRO locked. It never opens CAN. If the scanner loses power,
repeat the USB-only preflight before attaching OBD. A failed preflight requires
review of its receipt before any vehicle step.

For an authorized parked run, use `--confirmation CONFIRMATION.json` instead.
The tool requires zero-speed responses from advertisers and attributes battery
values to each responding ECU that advertised the PID. It records a terminal
result only after CAN close and a held/closed status reply. A failed check is
recorded as a stopped capture and must be investigated before any second run.
The host-only checks do not change the firmware or the diagnostic query budget.
