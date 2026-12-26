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
