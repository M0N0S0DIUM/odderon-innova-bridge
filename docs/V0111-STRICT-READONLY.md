# V0111 strict read-only vehicle-test candidate

This branch deliberately trades standalone functionality for a narrow vehicle-test boundary. It is not a general-purpose replacement for V0110.

- Boot enters diagnostic hold, CAN closed, radio disabled, Pro unavailable. Physical menus cannot unlock Pro or start active scans. USB command V returns V0111 and status includes strict_readonly.
- Only explicit USB read requests and physical ISO-TP CTS frames can reach the final transmit mailbox. No internal silent loopback exception, automatic bitrate selection, or physical bus discovery is allowed. Only HS-CAN on pins 6/14 at 500 kbit/s is supported. 11-bit requests are limited to standard emissions targets; 29-bit normal-fixed diagnostic requests are allowed, but a diagnostic-looking identifier is not proof of a qualified ECU.
- Application request pacing is at least 1000 ms in firmware. ISO-TP flow control is exempt; host software must bind it to an actual transaction. Error warning, error passive and bus-off block TX. Hardware TX completion is not established by the software queue acknowledgment.
- No runtime escape from diagnostic hold. USB bootloader command is unavailable in this image; use the previously verified physical recovery entry with OBD disconnected before further updates. Preserve the known-good image and recordings first.
- Battery capture supports advertised standard PIDs 015B, 0142, 019A and 01B7. The host receipt now includes per-ECU readings, derived pack power with unverified polarity, and cell-temperature spread when both supported endpoints are available. No new unverified manufacturer DIDs are enabled. SOC is not state of health. Standalone battery display is outside this candidate's scope.
- Existing bounded host acquisition accepts V0111 and still requires operator confirmation. Firmware cannot prove vehicle gear or distinguish all proprietary meanings; no live vehicle testing is authorized by this source change.

## Release gate

This is an uncompiled and unflashed candidate at the time of writing. Run the full host regression suite and ARM build, including application-slot checks. Use an isolated, properly terminated CAN bench to validate boot with zero transmitted frames, explicit passive mode, correct bitrate, read whitelist, wrong-service rejection, rate limit, link loss, re-enumeration and physical recovery. Confirm CAN analyzer observes no prohibited frames, and that requested reads complete with ISO-TP flow control. Verify battery decoder fixtures and host pacing against the firmware clock before stationary vehicle acquisition. Do not use a physical vehicle to inject malformed frames or deliberately exercise write requests.

No merge, flash or live vehicle operation was performed.
