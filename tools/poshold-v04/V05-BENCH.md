# Horizontal fusion shadow v0.5 + DShot (Nexus-X)

**Bench diagnostics only.** No path to cyclic, collective, throttle, mixer or arming.
The estimator starts with a provisional magnetic reference, requires healthy
calibrated ACC and MAG samples and valid native UBX NAV-PVT. It runs without
arming or AUX position-hold activation. The provisional reference explicitly
inhibits even hypothetical shadow corrections. The estimated delay is not measured
transport latency; the provisional declination is not a heading calibration.
This build retains the v0.4-dshot changes, stock sensor/control/arming settings
and manufacturer Nexus-X defaults. Personal configuration must be backed up
and restored separately.

## Configuration (takes effect after save/reboot)

- `poshold_shadow_enable = ON` (diagnostic estimator)
- `poshold_shadow_gps_delay_ms = 200` (0–300; provisional)
- `poshold_shadow_gps_vel_noise = 5` (1–100 cm/s, measurement SD, squared in filter)
- `poshold_shadow_declination = 0` (east positive centidegrees; provisional)
- `gps_update_rate = 10`
- `blackbox_log_poshold = ON` (optional dedicated fields)
- `blackbox_log_gps = ON`, `blackbox_log_acc = ON`, `blackbox_log_mag = ON`,
  `blackbox_log_attitude = ON`
- `blackbox_mode = SWITCH` (assign BLACKBOX mode to a radio switch).
- `blackbox_rate_denom = 2` for a 2 kHz PID/Blackbox task rate (1 kHz target log).
  Verify actual frame timestamps and storage capacity; skip irrelevant fields
  if required. Record with blades removed and motor electrically disconnected,
  while disarmed. No flight test in this milestone.

## Optional named I/P fields (same N,E order as GPS)

phPos[0..1] mm, phVel[0..1] mm/s, phAcc[0..1] mm/s² (actual 100 Hz
duration-weighted IMU input); phImuAcc[0..1] mm/s² (last 500 Hz sample
after provisional declination transform); phEstAcc[0..1] mm/s² (Kalman state).
phFlags: bit 0 estimate valid, 1 IMU sample valid, 2 completed bin valid,
3 GPS clock valid, 4 provisional frame, 5 configured; status bits 16–23
(0 disabled, 1 wait IMU, 2 IMU fault, 3 wait GPS, 4 GPS quality, 5 GPS clock,
6 GPS timeout, 7 estimating). Invalid numeric fields are zero; invalid ages
are -1. phImuSeq, phImuAgeUs, phBinAgeUs, phGpsAgeUs (mapped epoch, not
receiver receipt age), phGpsAccepted, phGpsRejected, phResets,
phClockResidualUs, phTick, phGpsSeq. Sample/bin timestamps equal frame time
minus respective age. Counts are low 30 bits. New header settings record
the delay, velocity noise, declination and enable value. Native GPS G frames
retain original fields. The 1 kHz log repeats the held sample/state until the
next acquisition/update; it does not create extra sensor observations.

## Clock changes

Filter startup seeds bounded history at the first GPS measurement epoch, assuming
constant velocity before live IMU history is available. This lets subsequent
delayed fixes update history immediately. The mapped epoch is bounded by receipt
time; zero-delay jitter can no longer create a future observation. Age, clock
discontinuity and quality guards remain. The fixed position/acceleration
noise assumptions are retained; velocity measurement variance is configurable.

## Suggested comparison

Stationary 60 seconds, four measured walking legs around 10 m with 4–5 second
stops, 360-degree pirouette, return to marked start, 20 seconds stationary.
Record ground distances and stop times if practical. Collect a separate
straight-line acceleration/deceleration test only if capacity permits.
Never arm for this test.
