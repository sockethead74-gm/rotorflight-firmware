GPS Hold v0.12a and GPS Box v0.12a - EdgeTX RF2 configurator overlay
Install over existing Rotorflight 4.6 RF2 scripts. Back up SD card.
Merge SCRIPTS into SD root and overwrite all ten included Lua files.
Remove matching cached .luac files; reset compile flag is supplied.
Restart the transmitter. Both menu titles include firmware version.
Requires v0.12a (GH12). Each page uses atomic full-configuration
read/verify/commit but edits only its visible parameters; stale snapshots
are refused, so other settings are preserved. Save while disarmed.
No changes to flight control algorithms. Existing GPST decoder unchanged.
No BSTA/BALT telemetry configuration needed. GPSLive v0.6 is required
for packed GPST; old widgets do not understand it. Test disarmed and with
motor power physically disconnected and blades removed before flight.
