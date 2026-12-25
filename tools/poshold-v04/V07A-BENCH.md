# v0.7a — low-g acceptance and temporary navigation recovery

Shadow-only diagnostic update to v0.7. No actuator path and no changes to
the stock AHRS, PID, mixer, DShot, arming or governor code.

- Remove the 0.1g minimum specific-force magnitude check from imuShadowBuild.
  Zero/near-zero specific force occurs during unloaded flight. Retain the
  32g upper bound, finite, timestamp, rotation and magnetometer checks.
  Stock AHRS gravity-direction correction remains unchanged.
- After a deliberate AUX selection, loss of navigation health suspends the
  controller and clears its integral/target. If AUX remains selected, wait
  for 500 ms of continuously valid estimator updates including at least two
  more accepted GPS observations, then capture a new braking anchor at the
  current estimate. A repeated fault restarts the qualification interval.
  An initial deliberate request with unavailable navigation can also wait.
- Startup-high, receiver loss or invalid flight channels, failsafe/rescue
  conflict and disabled configuration retain OFF/ON interlock. AUX OFF
  cancels a pending recovery and masks commands immediately.
- Blackbox PH_CTRL_RECOVERING and PS_LOG_RECOVERING = bit 12 (4096).
  Existing fields and flag bits unchanged. NEED_OFF still denotes a hard
  switch interlock; no valid hypothetical command while recovering.
- This is diagnostic recovery only, not active-flight safety validation.
  No automatic return to an old position. Existing 15-degree shadow limit,
  estimator/controller gains, GPS quality/timeouts, and heading checks remain.

Host regressions include zero/0.004/0.099g specific force, upper magnitude and
nonfinite checks, GPS loss and IMU/backlog fault recovery, repeated faults,
new braking anchor, switch cancellation, boot-high and RX/rescue lockout.
For bench validation disconnect motor power; check the switch and logs with
normal GPS/MAG, including recovery after a temporary navigation fault.
