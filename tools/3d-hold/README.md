# 3D Hold v0.1 — Nexus-X diagnostic build

Baseline: Unified Lean v0.3, 22811ed. New estimator has no control authority.
Legacy horizontal and vertical controllers and estimators retain their existing update rates.
New task 3D_HOLD, 200 Hz: 5 ms duration-weighted earth-frame NEU bins from existing AHRS snapshots; no upright gate.
XY filter: legacy position/velocity/acceleration Kalman, m, m/s, m/s².
Covariances and jerk density converted by 0.0001; discrete observation variance doubled for 200 Hz.
Z filter: existing altitude/velocity/accelerometer-bias prediction and barometer correction with once-per-fix native GPS vertical velocity.
GPS epoch mapping and receipt-time fusion, no historical replay.
GPS altitude used for slow gated baro drift correction and degraded GPS altitude fallback.
CLI: hold3d_baro_drift_tau_s (default 60 seconds; zero disables drift correction); existing GPS delay and declination settings reused.
No new Lua settings in this version.
Blackbox POSHOLD field selection: new h3Pos[0..2], h3Vel[0..2], h3Acc[0..2] (mm, mm/s, mm/s²), h3Bias (mm/s²), h3BaroDrift (mm), h3GpsVelUp (mm/s), h3Baro (mm), h3RawAccelUp (mm/s²), h3Tick, h3GpsRejected, h3Flags.
Flags: bit 0 XY valid, bit 1 Z valid, bit 2 IMU, bit 3 magnetic reference fresh, bit 4 GPS fresh, bit 5 baro fresh, bit 6 GPS vertical velocity accepted/fresh, bit 7 degraded Z (GPS-only altitude).
Invalid axes log zero; inspect validity bits before interpreting analyses. Origins may differ from legacy estimates; compare relative movements.
Only bench-test initially with rotor made safe; check 3D_HOLD timing, CPU load, sensor axes, GPS and baro recovery and legacy behavior. Not flight-validated.
