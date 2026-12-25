# v0.6b — initial shadow switch activation

Same settings, logging, estimator, controller gains, and output isolation as
v0.6a. The third v0.6a bench activation coincided with a stale published bin
although contiguous IMU bins awaited service. New provisional requests now
process the bounded queue with the controller OFF and capture the newest
fresh estimate only if pre-service health/catch-up eligibility and post-service
freshness are both satisfied, with no intervening estimator reset. No output
on the capture tick; the first hypothetical output comes on a subsequent bin.
Existing active-request catch-up and confirmed correction gate are unchanged.
True stale queue, bad sensor, GPS/clock fault, RX/failsafe conflict and boot-high
lockout still require a fresh OFF/ON engagement. The 30 ms published validity
limit and queue limit are unchanged. No actuator path has been added.

Repeat the v0.6a disconnected-motor, disarmed bench test, including forward/back,
sideways and a full circle with nose following travel. Verify phCtrlFlags bit 1
throughout each held switch after acquisition, bit 7 absent except on real
fault, constant phCtrlTarget when valid, and RP vector limit. Short validity
gaps may still occur during stale publication. Host tests do not establish
flight readiness.
