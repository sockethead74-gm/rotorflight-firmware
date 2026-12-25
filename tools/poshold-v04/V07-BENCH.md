# v0.7 — Betaflight horizontal shadow port

**Bench/shadow diagnostic only. No angle target, mixer, servo or motor write from
this controller.** Preserve the v0.6b branch as the A/B baseline. Nexus-X
defaults, DShot/arming/governor changes, GPS 10 Hz default, AUX mode permanent ID
58 and Blackbox field layout are unchanged.

## Upstream source and scope

Pin: Betaflight tag 2026.12.2, GPL-3.0-or-later.
- [position_filter.c](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/flight/position_filter.c): existing identical Kalman math, unchanged.
- [position_estimator.c](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/flight/position_estimator.c): horizontal subset of gpsAccuracyR, gpsMeasurementReadyForFusion, feedGPSMeasurements and positionEstimatorUpdate. The same 100 Hz predict/update, Q=1500, Racc=1500, position R=160 and velocity R=200, scaled by hAcc/1000 and sAcc/300 and clamped 1–10x.
- [autopilot_multirotor.c](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/flight/autopilot_multirotor.c): setBrakingMode, xyBrakingUpdate, xySettledHoldUpdate and horizontal PIDAF with zero target velocity (F=0). Default stop threshold 10%, minimum 1 cm/s, 1.2s timeout, reversal exit. Frozen I while braking, then fixed position hold.
- [tasks.c](https://github.com/betaflight/betaflight/blob/2026.12.2/src/main/fc/tasks.c): data-ready consumer scheduling pattern. RF has one cooperative task; wake on complete IMU bin, periodic 10 ms fallback for safety checks; process estimates before new switch capture.

## Intentional RF differences

- Retain the proven RF earth-frame IMU, GPS native PVT, weighted 10ms bins and GPS epoch/quality guards; do not port vertical, optical flow, altitude, yaw, navigation waypoint, rescue, or multirotor actuator code.
- The latest valid GPS observation is fused at 100Hz for one observed GPS epoch interval. Initial interval 100ms (10Hz default); subsequent interval from iTOW; bounded to 500ms. Never apply a newly received observation to a pre-receipt IMU bin. No delayed-state history/replay. Keep epoch mapping for diagnostics and conservative freshness checks; no GPS delay compensation in state math.
- Existing poshold_shadow_gps_delay_ms still governs diagnostic epoch age/clock mapping, not a replay delay. Existing poshold_shadow_gps_vel_noise remains stored for compatibility but is not applied by the upstream adaptive R equation. Keep prior CLI settings for straightforward rollback. No hidden retuning.
- Use real IMU data even disarmed **only for diagnostics**. Keep RF stricter GPS/IMU loss/quality guards and boot-high or fault lockout; no auto-reengage. Require OFF/ON. No altitude control and no active flight.
- Preserve RF 15-degree vector limit, integral saturation freeze and N/E-to-RF pitch/roll map. Unlike BF full autopilot, no stick-velocity or nav feedforward, sanity fence/retry, or full pilot-command handling. Shadow only. A brake timeout captures the current point, not necessarily a physically stationary point.
- New bit 11 (2048) in phCtrlFlags labels BRAKING; clear means settled hold only when request/target-valid are set. Targets move during braking, then remain fixed. Same log field count.
- This is a deliberately limited upstream horizontal port, not a full Betaflight navigation or ArduPilot port.

## Validation

Host regressions: existing sensor, fault, scheduler, direction, DShot, arming,
governor, Blackbox tests plus new GPS accuracy/measurement expiry and braking
stop/reversal/timeout tests. Host struct size 552 B vs 7824 B for v0.6b. This is
not a target linker-map RAM measurement.

Offline replay of recorded v0.5 walking log using actual logged accel and GPS,
observed scheduler timing and the actual estimator C implementations, both
100% valid rounded (99.9935%); 1712 accepted GPS samples, zero rejected or
resets, 17125 bins each. Stationary window speed RMS (cm/s):
initial 1.131 -> 0.972; final 1.304 -> 1.213; held pauses (mean RMS)
1.437 -> 1.202. Difference of average start/end position 2.265 -> 2.838 m
(worse; not independent ground truth). No claim of position accuracy improvement.
The earlier hand-carried test is not a flight model, and GPS is not ground truth.
No physical flight or hardware validation.

## Bench procedure

Flash only the successful Nexus-X build; verify version, GPS and MAG, and AUX7
POSHOLD SHADOW mapping. Save current configuration before changing firmware.
Disconnect motor power/drive, keep rotor incapable of turning. Log GPS,
accelerometer, attitude, mag, poshold; keep existing sample-rate setting.
Outdoors with a clear sky, allow fix, stationary 1–2 min, enable switch while
stationary and move/stop/return; then separately switch on during a walk,
stop, release. Observe brake bit and moving target followed by settled hold,
direction and angle magnitude. Switch release must invalidate commands
immediately in logs. Do not use this build as an active position controller.
