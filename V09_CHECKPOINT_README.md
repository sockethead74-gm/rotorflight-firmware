# GPS Hold v0.9
Base firmware: ce0b7946c43152337f0ef14975296d6e555f5045 (gps-hold-v0.8).
Independent horizontal and vertical slew accel/decel, ramp time and jerk.
Horizontal defaults unchanged; new vertical defaults 3/5 m/s², 1/0.5 s,
5/10 m/s³. Existing shared controller, hold response, gains and estimator.
Initial non-slew recovery unchanged; mixed slew uses independent envelopes.
Combined slew no longer shares a scalar XYZ cap; scalar trajectory limit
diagnostics show maximum of active masks, actual per-axis references unchanged.
All linear/angular velocities and accelerations are integer tenths at the
configuration interface, with full SI conversions in the controller.
PG v4 migration preserves v0.7/v0.8 horizontal tuning and prior physical
velocity/acceleration settings, including legacy tilt-speed range.
New vertical defaults apply on migration. If zero vertical accel it inherits
horizontal accel; zero decel inherits group accel, zero jerk inherits braking
jerk, zero ramp bypasses time ramp. MSP GH9 schema 113 bytes.
Lua based on actual v0.7b three-column layout, no new layout logic.
Host tests and focused vertical reference test passed (2.21s old, 0.90s new
to |reference speed| <0.15m/s from -2.57m/s, not flight performance).
No gain scheduling or drag model. Bench/flight validation outstanding.
