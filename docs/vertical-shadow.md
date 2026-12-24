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
