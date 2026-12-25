# Horizontal shadow v0.4 – diagnostic acquisition
Base: gps-poshold v0.3d, e20415e05a21417b4e53bd9bda32f42ac2d1727f.
No modifications to the GPS/IMU shadow estimator/controller, activation rules,
PID or mixer. No active position-hold capability. The separate DShot/arming
changes are integrated as described below; vertical-shadow is not merged.

## Changes
- GPS parameter group extends by one byte at the end; version remains 0.
  Existing matching-version shorter configs load after reset, so the appended
  byte retains the new 10 Hz default. Existing settings are preserved.
- CLI gps_update_rate is 5–10 Hz, default 10; active for u-blox
  auto-config. Requested rate is integer milliseconds (1000 / Hz), not
  measured output. Receiver firmware may reject or limit the request.
- New native NAV-PVT diagnostics preserve receiver-resolution signed N/E/D
  velocities, MSL altitude, hAcc/vAcc/sAcc, and pDOP. The existing valid-only
  getter and estimator behavior are unchanged. A separate logging getter can
  expose invalid or stale samples with an explicit validity flag.
- Distinct parsed packets (including stationary coordinates) request G frames.
  Sequence and GPS time of week allow detection of dropped/duplicate epochs.
  The G frame also retains its existing periodic/home-change behavior.
  No unbounded queue: if multiple packets are parsed before Blackbox gets
  scheduled, only the most recent snapshot is available. This is detectable.
- Compass age is the time since the last successful calibrated mag reading,
  not an assurance of correct declination, orientation, magnetic environment
  or immunity to interference.

## G-frame extensions
All fields are absolute values (predictor 0). Standard G fields remain first.
Field definitions in the log header describe sign and encoding.
| Field | Meaning |
|---|---|
| GPS_pvtSeq | 32-bit receive-side publication counter (wraps) |
| GPS_pvtValid | 1 = valid 3D fix, communications healthy, receipt <=500 ms old; 0 = not valid |
| GPS_iTOW | receiver measurement epoch, milliseconds of GPS week |
| GPS_receiptUs | local parser-completion time, low 32 bits of microseconds |
| GPS_velN/E/D | native signed velocities, mm/s; positive D = down |
| GPS_hMSLmm | signed native altitude above mean sea level, mm |
| GPS_hAcc / GPS_vAcc | receiver-estimated horizontal / vertical accuracy, mm |
| GPS_sAcc | receiver-estimated speed accuracy, mm/s |
| GPS_pDOP | position DOP ×100, dimensionless |
| GPS_magFresh | 1 = calibrated healthy compass sample <=300 ms old |
| GPS_magAgeUs | elapsed microseconds; UINT32_MAX means unavailable |

For older providers before any NAV-PVT, all PVT fields are zero and invalid.
Use sequence and iTOW together; periodic home frames can repeat a snapshot.
iTOW is not the local clock; do not directly subtract GPS_receiptUs.
No full Blackbox-decoder/Configurator integration or real hardware data was
verified yet. Host tests use actual parser and frame writer with mocked I/O.

## Board image
The Nexus-X artifact embeds the manufacturer's pinned RDMS-NEXUS_X.config,
using the same validated layout as stock-nexus-x. Hardware defaults only:
not the flight model's UART remap, GPS/magnetometer setup, calibration,
receiver, rates, governor, or tuning. FLASH_CONFIG_ERASE=yes is deliberate
for this board-default image. Save the existing configuration and maintain
a known-good stock image before any controlled, drive-disabled bench test.
The experimental image is not flight-certified. Confirm build, configuration,
sensor communications and logs before any consideration of flight.

Local commands: bash tools/poshold-v04/run-host-tests.sh .
CI additionally builds the ARM target and reports flash/RAM usage before
embedding the defaults. No assumed geographic declination or latency is set.


## Combined DShot/arming variant
Integrates the eleven source-file changes from dshot-deadband commit
cbac687933c4d814366cfd9807f456c45fdec96b into horizontal shadow v0.4, retaining
the existing GPS-rate setting and horizontal-branch governor torque-assist fix.
The DShot workflow is intentionally not merged. Existing GPS tests and new
host tests exercise the real arming helper, governor guard, and production
DShot throttle mapping. The ARM build separately compiles the whole driver.

- dshot_throttle_deadband: 0–200 (tenths of a percent), default 0;
  main non-reversing DShot motor only.
- arming_throttle_threshold: 0–100 (tenths of a percent), default 0;
  independent of the DShot setting. The source branch's guarded exception
  is unchanged, including receiver validity, failsafe, governor compatibility,
  motor override and stopped-output/RPM checks and the arm-transition recheck.
- No threshold or deadband automatically enabled. These are not safety
  guarantees about actual ESC motor start or rotor movement. The combined
  firmware needs drive-disabled bench verification using the correct board,
  saved settings and a known-good rollback image; no hardware validation
  or flight test is implied by a successful host/ARM build.
