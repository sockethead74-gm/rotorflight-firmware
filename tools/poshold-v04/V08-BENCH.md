# v0.8: disarmed bench Angle Mode integration

Based on v0.7b + DShot/arming changes. This is **not a flight control release**.
The existing estimator, PIDAF controller, gains and shadow logs are unchanged.
The new optional adapter replaces the stick-derived desired roll/pitch in
Rotorflight's existing Angle Mode only. The existing rate PID, ground gain
(25%), trims, Angle Mode profile limit, yaw, collective, throttle and mixer
remain in place. The navigation output is still provisional, not certified.
New authority is disarmed-only and is dropped immediately on switch release,
arming, RX/failsafe/rescue conflict, large cyclic deflection, loss of Angle
Mode, or invalid/stale navigation. After a fault during bench selection,
release/reselect the switch. No flight authority; no autonomous re-engagement.
Shadow-only recovery remains unchanged.

## Setup

Remove main and tail blades and physically disconnect the motor from the ESC
before powering the helicopter's servos. Leave disarmed. Use the existing AUX7
shadow switch and select stock Angle Mode separately. Ensure a valid GPS fix
outdoors and a calibrated compass. Use a dedicated Blackbox switch; SWITCH
mode records even when disarmed. Do not assign AUX7 to ARM.

CLI:
```
set poshold_bench_enable = ON
set poshold_shadow_enable = ON
set blackbox_log_poshold = ON
set blackbox_log_gps = ON
set blackbox_log_acc = ON
set blackbox_log_mag = ON
set blackbox_log_attitude = ON
set blackbox_log_setpoint = ON
set blackbox_log_servos = ON
set blackbox_mode = SWITCH
save
```

Start with AUX7 released. First verify normal Angle Mode leveling and stick
response. With the model still disarmed, select AUX7, translate the model
slowly by hand and check that the requested swash tilt opposes displacement.
Repeat with nose facing different compass directions; check pitch/roll signs
and compare to the normal Angle Mode response. Release AUX7 and verify
immediate normal pilot angle response. Test large stick override only
disarmed. No powered rotor testing.

The existing poshold controller flag field (PH_CTRL_FLAGS) bit 13 (8192)
indicates bench angle selection. Check the stock rate setpoint and servo
channels, not merely the hypothetical controller values. Output angles are
treated as trim-relative Angle Mode angles in this bench adapter; stock
trim subtraction is retained. Physical sign/trim and compass reference require
bench validation. Disable poshold_bench_enable after testing and reboot.
