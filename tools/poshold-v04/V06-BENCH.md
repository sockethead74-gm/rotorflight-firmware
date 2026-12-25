# Horizontal estimator + controller shadow v0.6 + DShot (Nexus-X)

This diagnostic build retains the v0.5 estimator settings and DShot/arming
changes. It adds hypothetical controller requests only. There is no connection
to cyclic, rate/attitude setpoints, collective, throttle, mixer or arming.
The provisional magnetic reference remains unconfirmed, and the existing
certified correction output remains invalid. The prototype law is not a
validated trajectory planner. Do not interpret angle targets as servo commands.

Back up personal configuration before flashing. Restore it and verify normal
radio, sensor, failsafe and motor behavior with blades removed and motor
electrically disconnected. Retain the v0.5 logging settings, in particular
blackbox_log_poshold=ON, blackbox_log_gps=ON, blackbox_log_acc=ON,
blackbox_log_mag=ON, blackbox_log_attitude=ON. Use the existing 1 kHz logging
configuration and separate BLACKBOX switch. Check storage capacity.

The estimator runs continuously while enabled. The existing POSHOLD SHADOW
mode (permanent ID 58, AUX assignment independent of BLACKBOX) requests the
hypothetical controller. Switch OFF then ON with healthy inputs and a valid
estimate to capture the current estimated N/E position. OFF immediately masks
hypothetical commands in the log; a new engagement captures a new point.
RX loss, rescue/failsafe or invalid estimate cancels the request; recovery
requires a fresh OFF/ON cycle. There is no change in pilot authority.
Use a disconnected-motor bench test to verify this before considering flight.

Additional signed main-frame fields, in the same optional ph block:
- phCtrlTarget[0..1]: captured N/E position in mm (same origin as phPos).
- phCtrlRP[0..1]: proposed absolute roll/pitch attitude, centidegrees.
- phCtrlNE[0..1]: proposed N/E tilt components, centidegrees.
- phCtrlFlags: bit 0 switch, 1 request, 2 target valid, 3 output valid,
  4 provisional controller, 5 RX healthy, 6 conflicting mode,
  7 requires OFF, 8 armed, 9 ready, 10 large cyclic stick.
  Only interpret targets with bit 2 set and angles with bit 3 set.
  Unavailable values are zero. Controller runs per 100 Hz estimator bin;
  1 kHz logs hold the last value between updates.
The inherited prototype's 15-degree vector limit is unchanged. The
controller does not automatically move the target with sticks; this
diagnostic permits direct comparison with actual attitude and pilot input.
