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

Candidate is **not deployed**. Prior project image and candidate have passed the
existing flash tool's vector/48 KiB slot validation. Private hashes, metadata replies
and rollback image: `~/Documents/Reports/innova-parked-20261212/` on Lab. Flash only
after owner approval, USB bench only, disconnected from OBD. Existing flasher writes
application sectors 1–3 and checks CRC before boot; recovery bootloader and black-box
flash are retained. For rollback, disconnect OBD first and power cycle to clear hold,
then restore the preserved V0100 application with the existing flasher. Physical
rollback flashing and link-loss behavior remain bench commissioning gates.

Before vehicle access: confirm Park, parking brake and ignition state with operator;
obtain confirmation before any ignition change. Establish occupied-OBD-port routing,
USB continuity and laptop sleep inhibition. No unverified splitter or MCU adapter.
Read support masks before 015B/019A/0142, at no more than one PID query per second,
with bounded ISO-TP flow control, raw replies retained and no retries on error.
Temperature remains unavailable until an exact documented supported path is verified.
Never use session/security/control/reset/clear requests or unlock PRO. Unplug OBD
before USB disconnect/power cycle. Simultaneous Comma recording depends on verified
power/pass-through arrangements; it is not established by the USB bench check.
