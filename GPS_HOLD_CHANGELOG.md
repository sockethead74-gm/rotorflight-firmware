# Rotorflight GPS Hold changelog

## v0.18 — 2027-01-01 — Nexus-X development build (Skip excluded)

- Predictive floor protection uses conventional full-stop Box recovery, with the existing eligibility and output protections retained. The other Box faces remain reactive. Prediction is a nominal braking-distance estimate, not a guaranteed floor clearance. No Skip maneuver, settings, or audio.
- GPST remains signed 16-bit: four consecutive controller-mode bits, three consecutive Box-state bits, Box/home dirty, home-valid and MSP-permitted flags, five reserved bits, and collective-deadband sign. Waypoint Pending (7) replaces the separate waypoint-dirty bit; Waypoint Armed (6) indicates the acknowledged target. Box Unavailable is distinct from Waiting. No format marker or legacy GPST decoding.
- RF2 and GPSLive use the matched schema; FC remains authoritative for home/heading. Preserve the existing signed-integer mailbox, exact MSP waypoint acknowledgment and static-data synchronization. Do not mix v0.17 and v0.18 firmware/radio scripts.
- Menu and widget revision labels updated to v0.18. Configuration schema remains GH17 (no settings added). Existing voice pack and other controller logic retained; no Nexus-XR build.
- Host packing, Box, Lua layout/schema, mailbox and mocked bridge/first-arm tests passed locally. Actual radio appearance, motor-isolated testing and flight behavior remain unvalidated. Back up the preceding build and test with motor disconnected and blades removed first.

## v0.17 — 2027-01-01 — Nexus-X development build

- Optional Auto Yaw in GPS Waypoint settings, default OFF; existing manual-yaw waypoint behavior retained when OFF. After GO and exact MSP target acknowledgment, hold position while an outer proportional heading loop rotates the nose toward the waypoint. Latch the absolute horizontal bearing once from the current settled position; retain current heading for vertical-only or horizontally close targets. Translation starts within heading tolerance and the same heading reference is maintained continuously while moving. No re-alignment stop during travel.
- Default Yaw P Gain 2.0 s^-1, Max Yaw Rate 120 deg/s, Heading Tolerance 5 deg. Tolerance releases translation, not a yaw deadband. The existing Rotorflight yaw PID, tail mixer, feedforward, stop gains and compensation remain unchanged; the outer loop supplies the rate setpoint using the stock gyro sign. No new I/D gain or controller tuning changes.
- Ordinary yaw stick is ignored while Auto Yaw owns it; existing emergency override and output validity gates retained. Arrival, GO-to-ARM, OFF, failure and disarm release yaw authority. Upright-only Auto Yaw alignment: inverted GO remains in hover without yaw authority; yaw is inhibited while not upright during travel. Existing waypoint motion controller is unchanged. Bench Test Mode still inhibits all automatic GPS outputs including yaw. Motor-isolated tests first; never fly with Bench Test Mode enabled.
- Four new append-only PG5 settings; GH17 configuration schema 166 bytes. Updated RF2 menu versions and GPSLive labels. GPST mode 6 (WAYPOINT ARMED) covers yaw alignment, mode 5 only during translation. No new GPST bits, MSP waypoint wire change or mailbox changes; v0.16a integer precision fix retained.
- Rock Skip explicitly deferred to v0.18. No other feature changes. Host/model/syntax tests and compilation do not establish actual transmitter appearance or flight validation.

## v0.16a — 2027-01-01 — Lua-only fix for v0.16 firmware

- Fix split mailbox header decode on EdgeTX 2.12.6: its float32 division rounded 31-bit headers and corrupted sequence numbers. Use exact integer bitwise packing/extraction with the same wire format. Use exact signed-word diagnostic packing/extraction and signed coordinate decoding; no protocol, layout, state machine, timing or flight-control changes. GPSLive revision label v0.16a; configurator and HEX remain v0.16.
- Added a float32-sensitive transport regression which fails on v0.16 and passes on v0.16a, signed diagnostic nibble checks and odd-coordinate MSP data checks. Physical radio confirmation pending. Install three replacement Lua files together, remove stale compiled copies and power cycle the radio.

## v0.16 — 2026-12-31 — Nexus-X development build

- Replace the fixed 16-slot EdgeTX mailbox with two eight-word directional mailboxes (RF2 to GPSLive, GPSLive to RF2). Each direction has one 32-bit header and seven full signed 32-bit payload words; header carries type, sequence, acknowledgment, sender and acknowledged peer epochs. Stop-and-wait publication and independent header acknowledgments preserve pending payloads; cache replay on peer restart. No fragmentation, no extra slots. Six Box dimensions are now separate words. Home, waypoint, diagnostics and foreground heartbeat use typed messages. Widget transport receipt is distinct from the map-render acknowledgment, which echoes target ID, coordinates and bridge token before RF2 sends the unchanged MSP ACK.
- GPSLive debug adds Waypoint ACK YES (FC cleared dirty while active), NO (dirty pending), or -- (inactive/stale). GPST stays signed 16-bit with existing bit assignments and no additional sensor. Existing normal map, voice, debug selector and counters retained.
- GPS Waypoint setting Bench Test Mode (OFF/ON, default OFF, disarmed configuration commit only). ON reproduces the motor-isolated v0.15a live target preview and MSP GET/ACK at zero headspeed; all GPS automatic rate/collective outputs inhibited, including GO. Stock manual outputs still operate: disconnect motor and remove blades. Never fly with Bench Test Mode ON. Normal v0.15 flight behavior retained when OFF.
- PG5 appended configuration field preserves v0.15's complete prefix; matching RF2 menus v0.16, configuration schema GH16 (159 bytes). Install matching RF2 bridge, common mailbox script and GPSLive together. No new trajectory, mode priority, automatic yaw, touchscreen or control tuning changes.
- Host regression and mocked radio tests are not physical transmitter, bench or flight validation. Use staged motor-isolated tests first.

## v0.15a — 2026-12-31 — Nexus-X BENCH ONLY

- Dedicated non-flight bench firmware derived from v0.15. With the FC armed, a healthy full estimate, both other GPS mode switches OFF and a nonzero configured displacement, OFF-to-ARM (or OFF-to-GO) captures the real target without rotor speed, established hover or stick override prerequisites.
- Uses the unchanged v0.15 GPST mode 6, dirty bit, MSP GET/ACK and coordinate format. GO never starts movement; OFF/disarm clears the preview and a fresh selection creates a new ID.
- Automatic GPS rate and collective outputs are disabled for all GPS modes in this build; normal manual and stock firmware functions are not disabled. Motor physically disconnected and blades removed; never fly this build.
- Both Lua scripts and their interfaces are unchanged. Nexus-X HEX only; transmitter and bench validation outstanding.

## v0.15 — 2026-12-31 — Nexus-X development build

- Standalone waypoint AUX selection: OFF / ARM / GO. Existing AUX min/max are GO limits; new ARM range defaults to 1300–1699 µs (GO defaults to 1700–2100 µs). No overlap; waypoint AUX still defaults to disabled. Preserve previous offsets, speed and drag tuning. GPS Hold's global flight-authority enable remains required; its AUX switch is not.
- ARM establishes hover, captures position and heading, and latches a new Forward/Right/Up target. GO waits for the same target's acknowledgment, including a direct OFF-to-GO command. GO-to-ARM cancels the traversal, decelerates continuously to hover, then captures a new target. No resume or automatic repeat on arrival. OFF and emergency override restore manual authority; waypoint reactivation after override requires OFF. Manual yaw retained.
- GPST mode 6 indicates captured waypoint; bit 10 means target synchronization required. Existing Box status bits and sign/format marker unchanged. The RF2 decoder is still the only CRSF consumer. New MSP GET/ACK commands are limited to a valid pending target; acknowledgment echoes ID and coordinates. No general armed configuration writes or periodic in-flight polling.
- GPSLive displays a dotted path and X after receipt. The map consumes and acknowledges the target only when the target can be displayed (requires a valid home/GPS map and the map view visible). If acknowledgment fails, remain in hover and retry the transaction. Preview clears on arrival/cancellation. The two existing packed box dimension words preserve all six values, freeing four existing shared-memory slots for waypoint ID, latitude, longitude and altitude. Debug selector/counters retained.
- RF2 GPS Hold, Box and Waypoint menu version labels v0.15; MSP configuration schema GH15, 158 bytes. ARM fields added with existing sticky-header layout.
- GPSLive adds a synthetic "waypoint armed" voice announcement; existing voice pack retained, including v0.14 waypoint.wav. For direct GO, execution may follow ACK before a distinct armed telemetry sample reaches the radio.
- Blackbox TIMING_ACCURACY debug[4] records getMaxRealTimeLoad() in 0.1% units, alongside existing debug[0] CPU load; other debug fields/log schema unchanged.
- Existing trajectory math and tuning unchanged. Cross-mode arbitration, touchscreen selection, automatic yaw, predictive floor, and Rock Skip are deferred. Test with regular GPS Hold and Box switches OFF; no cross-mode behavior is claimed validated.
- Development release only. Host tests and build do not establish transmitter, bench, or flight validation.
