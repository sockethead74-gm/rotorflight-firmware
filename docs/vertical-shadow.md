# GPS-free vertical estimator — v0.1 shadow build

Based on stock-nexus-x Rotorflight 4.6.0. The normal altitude estimate, rescue, setpoints,
mixer and collective control are unchanged. Do not use this build as an autonomous altitude
hold controller. This is a measurement experiment. No GPS required or consumed by the new estimator.

Enable via CLI: `set debug_mode = VERTICAL_EST` then `save`. Select a Blackbox logging mode
appropriate to the bench test; debug channels are recorded at the existing log rate.
The debug estimator runs only when VERTICAL_EST is selected. The existing ALTITUDE mode remains unchanged.

| Channel | Value | Units |
|---|---|---|
| debug[0] | Raw barometer relative to initial shadow sample | cm |
| debug[1] | Estimated height | cm |
| debug[2] | Estimated upward velocity | cm/s |
| debug[3] | Mean earth-up acceleration (gravity removed) | cm/s² |
| debug[4] | Estimated effective acceleration bias | cm/s² |
| debug[5] | Latest barometer innovation | cm |
| debug[6] | Barometer sample age | ms |
| debug[7] | Status flags | bit mask |

Status: 1=healthy after warmup, 2=accelerometer fresh, 4=barometer fresh,
8=new barometer observation accepted, 16=rejected, 32=reset/initialization.
A reset captures a new relative reference on the next valid sample. Pressure drift
and accelerometer bias are not independently observable from barometer alone.
The preliminary noise parameters and thresholds are not flight validated.

Bench testing only initially, motor disabled and blades removed. Calibrate accelerometer
and barometer. Wait stationary, then lift/lower a known height manually, hold still,
and return to the starting level. Tilt slowly without translating to check gravity
projection. Review the logs and CPU timing before selecting any automatic outputs.


# v0.3 — shadow velocity PID and altitude hold

No collective outputs are changed. VERTICAL_EST retains its exact existing channel definitions. VERTICAL_CTRL and VERTICAL_PID run the same estimator and a read-only controller at ~100 Hz. The shadow request is a dedicated CLI-selected AUX channel (high >=1750); no new flight mode, pin mapping, or enforcement in stock control paths. Choose an AUX channel not already assigned to another effect. No arming, rescue, or failsafe paths are modified.

New configuration (`get vert_shadow`):
- `vert_shadow_aux`: 1-based AUX number, 0 disables. Switch low then high; no automatic retry.
- `vert_shadow_min_rpm`: measured, appropriate minimum powered flight headspeed for the specific model; 0 disables. Simulated control requires armed, airborne, spooled-up, governor ACTIVE, RPM at least this threshold, no active rescue/failsafe, receiver healthy, estimator valid. Does not support direct/bypass governor in this build.
- `vert_shadow_kp`, `ki`, `kd`: gain times 100, defaults 150, 50, 0. Units degrees/(m/s), degrees/m, degrees/(m/s^2), respectively. Provisional simulation-only gains, not flight tuning.
- `vert_shadow_altitude_kp`: 100 means 1/s; `vert_shadow_max_v`: 50 means 0.5 m/s for the outer altitude loop. Correction clamped to +/-5 degrees by default about configured nominal hover pitch (`vert_shadow_max_correction` in centidegrees, 500 default, CLI range 1–1500), further restricted by active profile and mixer bounds.

Fixed configured nominal hover feedforward, no manual-flight learning or adaptive update in this build. Reject or lock out >45 deg total inclination (cosine from rMat), bad estimator, invalid RX, airborne/power or rescue conditions; cycle switch low before re-engagement. Brake with zero velocity setpoint; capture height after |v| <= 0.15 m/s for 300 ms uninterrupted; no automatic return to brake. Hold uses bounded P height-to-velocity outer loop and PI+D velocity controller with measured bias-corrected acceleration, 5 Hz LPF and D=0 default. Conditional integrator anti-windup; initial integral starts at zero on activation (v0.5); normal conditional integration begins on the first step and persists across BRAKE-to-HOLD. No actual pilot handoff or stick override, tilt compensation, inverted control, automatic rescue, or actuator connection. Those need separate decisions/testing. Any future actuator implementation must be separately reviewed; this is not a flight-ready controller.

| Debug | VERTICAL_CTRL | VERTICAL_PID |
|---|---|---|
| 0 | height cm | P cdeg |
| 1 | velocity cm/s | I cdeg |
| 2 | filtered acceleration cm/s² | D cdeg |
| 3 | height target cm (diagnostic during braking) | limited correction cdeg |
| 4 | velocity target cm/s | hypothetical collective cdeg |
| 5 | configured hover collective cdeg (check valid flag) | manual collective cdeg |
| 6 | hypothetical collective cdeg | filtered acceleration cm/s² |
| 7 | status bitmask | status bitmask |

Status lower 2 bits: 0 off, 1 brake, 2 hold, 3 lockout. Additional bits: 4 configured hover usable within bounds; 8 reserved (always zero); 16 limited; 32 estimator healthy; 64 inclination allowed; 128 switch high; 256 powered/airborne; 512 active rate/mixer bounds valid and minimum RPM configured; 1024 switch valid; 2048 no rescue. Command zero when off/locked means no simulated output, NOT a physical collective command. Calibrate and bench check as previously. Host tests simulate fixed hover feedforward, braking, hold, limits, D, tilt and loss lockout. Shadow flight logs only after board/config regression and bench verification; no actual control authority.

Inverted hover stays on backlog. Bench logs from 2026-12-24: corrected estimator 100% healthy; stationary 584 s, maximum excursions -104/+73 cm, end -35 cm, velocity RMS 3.88 cm/s vs stock 13.09 cm/s. No estimator tuning changes.

## v0.3 collective scaling and live limits

The redundant `vert_shadow_pitch_scale` setting is removed. The controller uses the native Rotorflight nominal command conversion of 0.012 degrees per collective setpoint unit (1000 units = 12 degrees); the active rate curve provides the endpoints via `applyRatesCurve(FD_COLL, -1/+1)`. Mechanical calibration must still be correct. At each 100 Hz shadow-controller update, intersect the active rate endpoints with the configured stabilized collective mixer input min/max and convert to degrees. Clamp the simulated manual pitch and apply their intersection with the configured hover-relative output limit, including conditional integrator anti-windup. For +/-14 degree and +/-8 degree rate profiles the same conversion applies. Asymmetric mixer endpoints also work. If a profile change excludes the configured hover pitch, lock out a requested activation until valid bounds return and the switch is cycled. No servo-level or dynamic cyclic/collective allocation prediction, and no changes to the actual flight-control paths.

Experimental shadow PG version increased to 1 due to field removal. Old v0.2 shadow settings reset to defaults on incompatible config restore; remove the old pitch-scale CLI line and reapply desired AUX/minimum RPM/gain settings. Stock position configuration is unchanged. Host tests cover profile narrowing during braking, integrator saturation on both sides, invalid bounds and excluded hover feedforward. Both targets use the unchanged board-default embedding workflow.

## v0.4 fixed hover feedforward

The first shadow flight (2026-12-24, Embla, 2300 RPM) detected three activation requests but none engaged because the strict contiguous manual-learning window never qualified. The apparent manual hover median was 5.58 degrees. Remove manual learning, its timing/attitude thresholds and stale-estimate gate entirely. `vert_shadow_hover_pitch` defaults to 500 centidegrees (+5.00 degrees; positive upright-only), configurable per model, permitted CLI range 1–3000. Reject a baseline outside the current profile/mixer limits rather than silently clamping it. The existing 45-degree upright, valid receiver/sensor, airborne, headspeed, governor, rescue/failsafe and switch-cycle gates remain. The correction envelope is increased from +/-2 to +/-5 degrees and exposed as `vert_shadow_max_correction` (500 centidegrees default; CLI range 1–1500), yielding 0 to 10 degrees at nominal 5 before profile/mixer restrictions. PID gains, integrator seeding, 15 cm/s for 300 ms BRAKE-to-HOLD transition, estimator and logging mode/channel assignments are unchanged (status bit 4 now indicates valid configured hover, bit 8 always zero). No adaptation based on shadow PID integral; future closed-loop adaptive transfer remains deferred. Experimental PG version 2 resets incompatible shadow settings; restore AUX/min RPM and custom gains as needed. No output path is connected.

## v0.5 zero integral at activation

The recalibrated v0.4 flight (2026-12-24, Embla, 2300 RPM) engaged four times with a healthy estimator. Pilot-command matching seeded I to +/-5 degrees during fast climb/descent, counteracting P braking. Initialize I to zero at activation; normal conditional integration begins the same step. Preserve I on BRAKE-to-HOLD and leave all gains, configuration layout/defaults, estimator, logging, output limits and interlocks unchanged. Shadow only; no actuator connection.

## v0.6 DShot/arming integration

Merge `dshot-deadband` at `cbac687933c4` into `vertical-shadow` without changing the vertical v0.5 controller or estimator. Preserve both independent CLI families, host tests and validated board-default embedding. DShot main-motor deadband and arming-throttle threshold default to disabled (0); the existing branch's motor, RC, arming and governor eligibility changes are imported unchanged. Values are tenths of a percent: `dshot_throttle_deadband` 0–200 and `arming_throttle_threshold` 0–100. Verify arming/motor behavior on the bench with blades removed before flight; the merged firmware has not been flight-tested.

## v0.7 first active upright vertical hold

Active hold is explicitly enabled with `set vert_hold_active = 1` (default 0, shadow only). AUX defaults to 7, minimum headspeed 1300 RPM; existing interlocks remain. `vert_hold_engage_ms` defaults to 200 (0–2000 ms), blending from captured pilot command to live controller command. Any negative entry command is clamped to the upright range immediately. AUX release bypasses immediately and clears the controller. No added release ramp. PID and estimator run independent of debug selection when active enabled. Full 0-to-positive-profile/mixer intersection replaces `vert_shadow_max_correction`, which is removed. PG version 3 resets experimental settings; restore custom gains and AUX settings after upgrade. Stock manual path and rescue override retained. DEBUG_VERTICAL_PID channel 6 now logs applied stabilized collective in centidegrees (after rescue, before mixer). Status bit 8 indicates enabled active authority in BRAKE/HOLD at controller update. VERTICAL_CTRL unchanged; GPS-free estimator unchanged. This is experimental and requires independent bench/integration checks and controlled testing before flight.

## v0.8 — vertical hold with pilot-commanded movement

CLI names use explicit units: vert_hold_kp_x100=300, vert_hold_ki_x100=100, vert_hold_kd_x100=0, vert_hold_altitude_kp_x100=100, vert_hold_hover_deg_x100=500, vert_hold_min_deg_x100=-300, vert_hold_deadband_deg_x100=100, vert_hold_correction_mps_x100=50, vert_hold_move_mps_x100=200 (0 disables pilot movement), vert_hold_tilt_comp_pct=50, vert_hold_engage_ms=200, vert_hold_min_rpm=1300, vert_hold_aux=7, vert_hold_active=0. Experimental PG version 4 (same numeric PG ID) resets experimental settings; remove old vert_shadow lines from CLI restores and reapply custom settings. Stock PGs unchanged. Full command scaled by 1+k*(1/cos(tilt)-1), including PID and negative pitch; actual output limits transform to unscaled PID domain for anti-windup. Initial BRAKE then HOLD averages applied stabilized pitch for one second after entry blend completes. While waiting, stick has no movement authority. Capture becomes fixed stick-neutral, not feedforward. Enter deadband once to synchronize. MOVE commands velocity with equal pitch sensitivity on both sides using shorter stick span, saturating longer side; zero span leaves HOLD only. Return to deadband -> BRAKE -> HOLD with no repeat capture. AUX release resets all new state and immediately restores stock manual pathway. Existing interlocks and rescue priority unchanged. No hardware flight validation yet.

Existing debug IDs unchanged; VERTICAL_MOVE appended. Channels: 0 manual pitch cdeg, 1 captured neutral cdeg, 2 target velocity cm/s, 3 estimated velocity cm/s, 4 controller command cdeg, 5 capture time ms, 6 applied stabilized collective cdeg (after rescue, before mixer), 7 status. All controller debug modes retain prior status lower two bits; MOVE encoded as HOLD + bit 4096, initial capture bit 8192, waiting for synchronization bit 16384. VERTICAL_PID correction is unscaled limited PID correction; command includes tilt scaling. VERTICAL_CTRL unchanged. Capture in shadow-only mode uses simulated command.
