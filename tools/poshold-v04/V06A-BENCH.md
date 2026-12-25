# v0.6a — shadow scheduler catch-up

All v0.6 logging fields, CLI settings, AUX mode ID 58, estimator tuning,
controller law and DShot/arming settings remain unchanged. See V06-BENCH.md.

Field log showed two premature controller lockouts when the published estimate
exceeded its 30 ms freshness limit while fresh contiguous IMU bins awaited
service. The v0.6a adapter permits an already-requested provisional controller
to process that bounded backlog, provided the IMU and GPS clock are fresh and
the oldest queued bin remains within its existing 30 ms limit. The published
estimate and hypothetical commands remain invalid in logs until fresh again.
A genuine sensor/clock/queue fault or fusion reset still cancels the request
and requires a new OFF/ON engagement. No change to the confirmed correction
gate, new engagement freshness check, or actuator paths.

Repeat the v0.6 disconnected-motor bench logging test with AUX7 held. Check
that phCtrlFlags bit 1 stays set throughout each request, bit 7 is not latched
by a short scheduler delay, and the target does not change. Bit 3 may briefly
clear while the published estimate is stale; this is intentional. The target
and command data are invalid/zero during stale intervals. No flight readiness
is implied by host tests alone.
