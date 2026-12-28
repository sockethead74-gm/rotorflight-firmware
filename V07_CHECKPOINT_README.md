# GPS Hold v0.7 source checkpoint — code only
Base: sockethead74-gm/rotorflight-firmware, gps-hold-v0.6, commit 304bea837bbb8e958ad408b3a435fa190de1d364.
This ZIP contains changed/new files only, to overlay that exact baseline. The v0.6 branch is untouched.
No remote branch, ARM compile, hardware test, or flight approval. The workflow is prepared for Nexus-X only.
 
## Changes
- Normal slew and slew stopping use separate max acceleration/deceleration, linear ramp times, and jerk caps. XYZ trajectory and PID remain shared. Existing high-speed initial recovery path and attitude/collective authority checks remain unchanged. Holding with no pending slew retains the prior responsive trajectory law rather than using the gentle ramp.
- Default max slew acceleration/deceleration: 2.0 m/s²; ramp times 3.0/1.0 s; hard jerk caps 2.5/2.5 m/s³. Default effective rates: 0.667/2.0 m/s³. Velocity approach tapers acceleration; reversal first targets zero in the reversing group.
- Common acceleration FF gain defaults to 100%, raw range 0–1000 (%); remains separate from airflow compensation.
- Predict a per-group stopping endpoint with deceleration parameters; correct the mixed-axis prediction using the integrated reference endpoint rather than a late measured GPS capture. Initial endpoint calculation is approximate for non-collinear motion.
- Config fields use integer tenths for translational acceleration and jerk; PG v3 migration preserves equivalent v0.6 values, including prior slew accel and full 65535 m/s³ old braking jerk range. Fresh defaults use 2.0; migrated v0.6 with 1 m/s² will remain 1.0 (raw 10).
- Existing CLI min/max physical limits preserved for existing values. Rotorflight's U32 CLI supports zero-based ranges only, so widened braking jerk CLI reports 0–655350; effective valid range remains 10–655350. GH7 Lua validates the actual range.
- New optional zero values: zero decel max inherits max slew acceleration, zero slew jerk inherits braking jerk, zero ramp time bypasses the time ramp but keeps jerk limit. These are documented implementation assumptions for review, not new flight restrictions. Zero feedforward disables it.
- GH7 protocol 97 bytes; old Lua versions rejected. Lua raw integer fields, fixed unit/multiplier/range suffix on each parameter line; grouped motion limits and distinct v0.7 title. Actual radio rendering not verified.
- Existing Blackbox fields remain; h3cLimitFlags bit 8 (256) identifies normal slew decel. New parameter headers included.
- No drag model, new navigation, new convergence time parameter, or new recovery restrictions.

## Host validation
- Estimator stationary, climb, GPS/mag loss, IMU loss, barometer loss: pass.
- Existing controller tests (trajectory, recovery, axis hold, neutral, antiwindup), PG migration from v0.3/v0.4/v0.5/v0.6: pass.
- Three simplified planar closed-loop slew trials including combined axes: pass; all stabilize within test tolerances.
- New 200Hz ideal-reference ramp test: 0.2 m/s command reaches 0.200 m/s with peak reference acceleration 0.365 m/s²; full speed ramp, reversal, release, feedforward gain zero and fallback settings pass.
- Lua syntax, GH7 roundtrip (including max 32-bit braking jerk), raw field mock layout and cross-check GET/SET order: pass. Radio screen dimensions not physically verified.
- Full target compile, full stock RF regression tests, actual model/actuator dynamics, flight-log replay and real flight test remain outstanding. Host tests are not proof of flight safety.
