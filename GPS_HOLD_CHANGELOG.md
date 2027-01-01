# Rotorflight GPS Hold changelog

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
