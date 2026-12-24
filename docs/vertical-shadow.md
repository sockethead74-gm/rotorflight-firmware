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


# v0.2 — shadow velocity PID and altitude hold

No collective outputs are changed. VERTICAL_EST retains its exact existing channel definitions. VERTICAL_CTRL and VERTICAL_PID run the same estimator and a read-only controller at ~100 Hz. The shadow request is a dedicated CLI-selected AUX channel (high >=1750); no new flight mode, pin mapping, or enforcement in stock control paths. Choose an AUX channel not already assigned to another effect. No arming, rescue, or failsafe paths are modified.

New configuration (`get vert_shadow`):
- `vert_shadow_aux`: 1-based AUX number, 0 disables. Switch low then high after learning; no automatic retry.
- `vert_shadow_pitch_scale`: measured centidegrees per 1000 units of Rotorflight pre-mixer collective command. 0 disables; verify with blades removed and motor disabled, calibrated geometry and pitch gauge. Do not infer this value from mixer limits or RC percentage.
- `vert_shadow_min_rpm`: measured, appropriate minimum powered flight headspeed for the specific model; 0 disables. Learning and simulated control require armed, airborne, spooled-up, governor ACTIVE, RPM at least this threshold, no active rescue/failsafe, receiver healthy, estimator valid. Does not support direct/bypass governor in this build.
- `vert_shadow_kp`, `ki`, `kd`: gain times 100, defaults 150, 50, 0. Units degrees/(m/s), degrees/m, degrees/(m/s^2), respectively. Provisional simulation-only gains, not flight tuning.
- `vert_shadow_altitude_kp`: 100 means 1/s; `vert_shadow_max_v`: 50 means 0.5 m/s for the outer altitude loop. Correction clamped to +/-2 degrees about learned pitch.

Learn contiguous 1 s manual stable window (<=15 deg tilt, speed <=0.1 m/s, acceleration <=0.3 m/s^2, pitch positive and stable within 0.25 deg); then smooth at ~1 s time constant. Freeze during aerobatics or simulated engagement. At entry require hover learned within 60 s. Reject or lock out >45 deg total inclination (cosine from rMat), bad estimator, invalid RX, airborne/power or rescue conditions; cycle switch low before re-engagement. Brake with zero velocity setpoint; capture height after |v| <= 0.15 m/s for 300 ms uninterrupted; no automatic return to brake. Hold uses bounded P height-to-velocity outer loop and PI+D velocity controller with measured bias-corrected acceleration, 5 Hz LPF and D=0 default. Conditional integrator anti-windup; initial integral seeds manual-command continuity within available correction authority, which is not guaranteed outside +/-2 deg. No actual pilot handoff or stick override, tilt compensation, inverted control, automatic rescue, or actuator connection. Those need separate decisions/testing. Any future actuator implementation must be separately reviewed; this is not a flight-ready controller.

| Debug | VERTICAL_CTRL | VERTICAL_PID |
|---|---|---|
| 0 | height cm | P cdeg |
| 1 | velocity cm/s | I cdeg |
| 2 | filtered acceleration cm/s² | D cdeg |
| 3 | height target cm (diagnostic during braking) | limited correction cdeg |
| 4 | velocity target cm/s | hypothetical collective cdeg |
| 5 | hover collective cdeg (check valid flag) | manual collective cdeg |
| 6 | hypothetical collective cdeg | filtered acceleration cm/s² |
| 7 | status bitmask | status bitmask |

Status lower 2 bits: 0 off, 1 brake, 2 hold, 3 lockout. Additional bits: 4 hover valid; 8 learning; 16 limited; 32 estimator healthy; 64 inclination allowed; 128 switch high; 256 powered/airborne; 512 pitch/RPM configured; 1024 switch valid; 2048 no rescue. Command zero when off/locked means no simulated output, NOT a physical collective command. Calibrate and bench check as previously. Host tests simulate learning, braking, hold, limits, D, tilt and loss lockout. Shadow flight logs only after board/config regression and bench verification; no actual control authority.

Inverted hover stays on backlog. Bench logs from 2026-12-24: corrected estimator 100% healthy; stationary 584 s, maximum excursions -104/+73 cm, end -35 cm, velocity RMS 3.88 cm/s vs stock 13.09 cm/s. No estimator tuning changes.
