GPSLive v0.7 - GPS Hold / GPS Box v0.12b

INSTALL
Copy WIDGETS/GPSLive/main.lua to the same path on the radio SD card. Keep the
existing WIDGETS/GPSLive/voice folder; this package does not replace audio assets.
Keep the installed, working SCRIPTS/RF2/rf2tlm.lua and RF2BG unchanged.

TELEMETRY AND SYNCHRONIZATION
- GPST telemetry ID 118 / SID 0x12F0 remains unchanged (signed 16-bit, precision 0).
- Existing Alt telemetry is used for relative altitude display.
- No BSTA/BALT telemetry sensors are required.
- No periodic MSP polling is performed.
- FC sets the GPST data-dirty bit when home is captured or box dimensions change.
- TX detects dirty, requests dimensions and (when captured) home/heading via MSP,
  validates and caches the snapshot, sends the MSP acknowledgment, then waits for
  the FC-owned dirty bit to clear.
- Failed stages retry at a bounded rate, up to three attempts, only while the FC
  permits the transfer. No MSP requests or retries after the safe home-read window.
- Home read permission and home validity are separate status bits.

BENCH TEST FIRST
With motor power physically disconnected and blades removed, verify native
Rotorflight telemetry, first-arm home capture, complete box snapshot, dirty-bit
clearing, Box Mode boundary display, and no MSP traffic after the safe window.
Do not rely on Box Mode as flight protection until bench testing is complete.
