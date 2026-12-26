/* GPL-3.0-or-later. Assert feature dependencies after target/common defaults. */
#pragma once
#if !defined(USE_ACC_SPI_ICM42688P) || !defined(USE_GYRO_SPI_ICM42688P) || !defined(USE_BARO_DPS310) || !defined(USE_MAG_QMC5883) || !defined(USE_GPS)
#error "Nexus lean: required navigation sensors missing"
#endif
#if !defined(USE_FLASH_W25N01G) || !defined(USE_FLASHFS) || !defined(USE_FLASHFS_LOOP) || !defined(USE_USB_MSC) || !defined(USE_BLACKBOX)
#error "Nexus lean: required Blackbox or USB storage missing"
#endif
#if !defined(USE_SERIALRX_CRSF) || !defined(USE_SERIALRX_SPEKTRUM) || !defined(USE_SERIALRX_SRXL2) || !defined(USE_TELEMETRY_CRSF) || !defined(USE_TELEMETRY_SRXL) || !defined(USE_MSP_OVER_TELEMETRY)
#error "Nexus lean: required receiver or telemetry missing"
#endif
#if !defined(USE_DSHOT) || !defined(USE_DSHOT_TELEMETRY) || !defined(USE_PWM_OUTPUT) || !defined(USE_ESC_SENSOR) || !defined(USE_TELEMETRY_CASTLE) || !defined(USE_AM32_FORWARD_PROGRAMMING) || !defined(USE_RPM_FILTER) || !defined(USE_DYN_NOTCH_FILTER)
#error "Nexus lean: required ESC/flight features missing"
#endif
#if !defined(USE_IMU_SHADOW) || !defined(USE_POSHOLD_SHADOW) || !defined(USE_PINIO) || !defined(USE_CLI)
#error "Nexus lean: custom hold / XR PINIO / CLI support missing"
#endif
#if defined(USE_SDCARD) || defined(USE_CMS) || defined(USE_LED_STRIP) || defined(USE_SERIALRX_IBUS) || defined(USE_SERIALRX_GHST) || defined(USE_SERIALRX_SBUS)
#error "Nexus lean: removed features unexpectedly enabled"
#endif
