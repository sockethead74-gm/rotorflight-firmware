# v0.9 experimental armed Angle Mode position hold

Same position controller, estimator, gains, angle cap, trim convention,
DShot modifications and Angle Mode injection as v0.8. This is experimental,
not a validated autopilot. Heading/reference remains provisional.

New CLI setting `poshold_flight_enable` is OFF by default; it does not reuse
v0.8's persisted bench permission. Bench permission remains disarmed-only.
Firmware permits experimental authority when armed, stock governor reports
spooled up, Angle Mode selected, AUX switch selected after a healthy observed
OFF, valid estimator output, upright, healthy RX, no rescue/failsafe or
>50% stick deflection. Armed/disarmed/spool loss or active navigation fault
requires releasing/reselecting the switch. Shadow recovery is unchanged.
No changes to yaw, collective, throttle or inner PID. Full existing Angle
Mode gain applies when Rotorflight marks the model airborne.

Blackbox phCtrlFlags bit 14 (16384) indicates armed flight angle selection.
Bit 13 remains the bench selection flag. All other fields unchanged.

Before powered testing, physically disconnect the motor and remove blades,
repeat the v0.8 bench override check, and verify ordinary Angle Mode is
controllable and the compass heading matches the heli in a clear outdoor area.
Keep AUX7 released during spoolup, takeoff, landing and whenever not testing.
First active test only after established manual hover in a clear flight area;
release the switch immediately at any abnormal response. Default to OFF
until ready to intentionally test and revert after testing.
