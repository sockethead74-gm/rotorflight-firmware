# Nexus lean phases 1–3 (unified v0.3)
Opt in: `make STM32F7X2 OPTIONS="USE_IMU_SHADOW USE_POSHOLD_SHADOW USE_NEXUS_LEAN" FC_VER_SUFFIX="unified.3lean" FLASH_CONFIG_ERASE=yes`.
No custom control or MSP code changed. Same RF2 UP2 schema as unified v0.3.
Both images share one executable and embed separate board defaults pinned to rotorflight/rotorflight-targets commit 1d9cb4dc6f85c7895c2b089f4b8aa776ca3d3bd3.
Retain ICM42688P, SPL06/DPS310, QMC5883L, GPS, W25N02KV (W25N driver), onboard Blackbox/EMFAT USB access, CRSF/ELRS, Spektrum DSM/SRXL/SRXL2 and all ESC telemetry/programming. Retain S.Port/FBUS peripheral masters and shared SmartPort dependency to avoid ESC regressions. No SD card, CMS, addressable LED strip, unused sensor and NOR/stacked flash drivers, or unused receiver protocols. Keep onboard LEDs and XR PINIO. No ESC decoder cuts.
Use the correct board image, back up CLI config before any flash, do not restore unrelated settings blindly. Check gyro/acc/baro/mag detection, CRSF or Spektrum channel/failsafe, blackbox logging/download/erase, USB, ESC/RPM/governor, motor/servo outputs with motor disconnected before any flight.
