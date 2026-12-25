# v0.7b — configurable horizontal shadow gains

Shadow-only extension of v0.7a. No position commands are connected to the
flight control path; no return-to-position or navigation mode is added.
All estimator, sensor checks and recovery policies from v0.7a are unchanged.

| CLI parameter | Default | Range |
| --- | ---: | ---: |
| poshold_shadow_position_p | 30 | 0–200 |
| poshold_shadow_position_i | 30 | 0–200 |
| poshold_shadow_position_d | 30 | 0–200 |
| poshold_shadow_position_a | 30 | 0–200 |
| poshold_shadow_max_angle | 25 | 5–50 degrees |

Use `set ...`, then `save` to persist and reboot. Gains are sampled and
scaled at shadow initialization, not changed while running. Zero disables
that gain. D=0 also zeros drag. Coefficients are Betaflight 2026.12.2
P*.004, I*.00017, D*.01, A*.0015; the default drag coefficient remains 50
(.01), clamped at half D as upstream. Unlike the exploratory offline replay,
drag does not scale proportionally at all D values. The default controller
math is unchanged except 25 degrees instead of 15, and gain calculation
is now parameterized. The angle is a vector-magnitude cap on the logged
hypothetical command, not a change to Rotorflight angle-mode settings.

The config fields append after the version-0 PG prefix. RF pgLoad resets to
defaults then overlays the saved prefix, so retained legacy settings are
preserved; use a backup before flashing and verify afterward. Existing
Blackbox layout and AUX ID 58 are unchanged. Record the output of
`get poshold` with each test log to identify the exact gain settings.

Host tests verify the real reset template and legacy prefix, independent
gain scaling, zero gain, bounds, configured vector saturation, actual
PG-to-controller integration, persistence through transient GPS recovery,
and previous v0.7a tests. No closed-loop or hardware validation.
