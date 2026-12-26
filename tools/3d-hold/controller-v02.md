# 3D Hold v0.2 — source only
Nexus-X first; v0.1 remains the estimator validation baseline.
Default hold3d_active=OFF: legacy controller retains authority, native
controller computes/logs only. ON: native controller has exclusive hold
authority; pilot and stock rescue remain available. Set while disarmed.
No automatic rescue, return home, governor or throttle command. On loss of
eligibility release control and require a healthy switch OFF then ON.
Use original horizontal hold AUX channel and range. Vertical-only is an
explicit configuration selection, not an automatic fallback.

The estimator is NEU, SI units; controller runs at 200 Hz. CLI gain,
acceleration, speed values are hundredths of full units; collective in
tenths of degrees; angular rate and acceleration are degrees/s and
degrees/s². Controller Blackbox numeric vector/rate/angle fields are
thousandths of full units; mode, flag and sign fields are integers.
Modes 0 OFF, 1 ALIGN, 2 BRAKE, 3 HOLD, 4 SLEW.
Flags: 1 valid, 2 native authority selected, 4 saturated, 8 sticks neutral seen.
Hover adaptation disabled by default. No commanded max tilt; acceleration
magnitude constrained, collective alignment ramp and physical pitch limits
apply. Upright-only default ON. No flight qualification or build performed.

Before active use: validate v0.1 estimator, compile and run host tests,
compare shadow outputs against legacy with logs, verify signs in all
orientations including board inversion, confirm RPM timeout per sensor,
verify switch release and faults on bench without blades, then staged
flight testing at a clear site. The code is experimental, not flight-ready.

Phase limits: hold3d_braking_accel (default 1000 = 10 m/s²) applies until the first XYZ capture. hold3d_slew_accel (default 300 = 3 m/s²) applies after first capture until disengagement, including correction, stick-release braking, recapture and realignment. Both cap the total acceleration vector before gravity is added. The configured total limit can exceed g in any direction; both acceleration settings accept up to 100 m/s². The defaults are unchanged. Only recovery orientation is latched: instantaneous collective polarity is selected independently from the signed thrust vector; both polarities are legal. No downward thrust component is discarded. Near zero thrust (<0.01 m/s²), command zero pitch and target the latched hover axis. Near a horizontal thrust vector (|Up|/magnitude <= 0.05), retain the previous polarity to avoid chatter; outside that band choose the rotor axis in the latched recovery hemisphere. Alignment gating, angular limits and the existing configured rate-profile and mixer collective travel still apply; there are no additional 3D Hold min/max pitch parameters. an arbitrary mixed-axis crossing may require realignment. Positive/negative collective uses one symmetric hover magnitude (hold3d_hover_pitch, default 5 degrees); inverted hover is negative and either polarity uses the same magnitude. Optional adaptation adjusts that single magnitude for the current engagement. The 10 m/s² limit is a requested acceleration magnitude, not a guarantee of achievable acceleration. Blackbox h3cSign logs recovery orientation and h3cThrustSign logs actual requested polarity (-1, 0, +1). The config slots retain their order; these settings were not released in a compiled v0.2 build. Tests are source-only until authorized.

Shared maximum slew speeds use 0.1 m/s CLI/Lua resolution (`horiz_hold_move_mps_x10`, `vert_hold_move_mps_x10`), unchanged physical defaults of 6.5 and 5.0 m/s and existing physical ranges. Append-only EEPROM migration rounds older values to tenths; UP2/UP3 still transmit hundredths for protocol compatibility. Legacy controller conversions retain their original physical units.

Initial native controller defaults derived from Unified v0.3 tuning: XYZ position Kp 1.00, XY velocity Kp/Ki/Kd 2.00/0.10/0.26, Z velocity Kp/Ki/Kd 5.88/1.96/0.00. CLI and MSP values are hundredths. The vertical conversion uses gravity divided by the nominal 5-degree hover pitch; XY is an approximate small-angle conversion, not an exact response match. These are shadow-validation starting gains only; no flight validation has been performed. Existing legacy controller settings are unchanged.
