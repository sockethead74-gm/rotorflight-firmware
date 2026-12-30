GPS Hold v0.12b and GPS Box v0.12b - EdgeTX RF2 configurator overlay

INSTALL
- Merge the included SCRIPTS folder into the EdgeTX SD-card root.
- Overwrite the included RF2 Lua files.
- Remove matching cached .luac files and restart the transmitter.
- Both GPS Hold and GPS Box appear as separate menus with the version in the title.
- Save configuration changes while disarmed.
- Keep the installed, working RF2TLm telemetry decoder unchanged; this package does
  not replace rf2tlm.lua or RF2BG.

The two configurator pages use atomic full-configuration read/verify/commit but
edit only their own parameters. Stale snapshots are refused so settings on the
other page are preserved.

No new telemetry sensors are required. GPST remains the packed status field.
The GPSLive widget update is supplied separately under WIDGETS/GPSLive.

BENCH TEST FIRST
Physically disconnect motor power and remove blades. Verify normal Rotorflight
telemetry, home capture, box-dimension synchronization, dirty-bit clearing,
regular Hold priority, and no MSP traffic after the safe home-read window closes.
This is a development build; radio and flight validation are outstanding.
