/* GPL-3.0-or-later. Optional Nexus-X / Nexus-XR profile; no control-law changes. */
#pragma once

// Phase 1: ICM42688P (shared ICM426xx driver), SPL06/DPS310, QMC5883L.
#undef USE_ACC_SPI_MPU6000
#undef USE_GYRO_SPI_MPU6000
#undef USE_ACC_SPI_MPU6500
#undef USE_GYRO_SPI_MPU6500
#undef USE_ACC_SPI_ICM20689
#undef USE_GYRO_SPI_ICM20689
#undef USE_ACCGYRO_BMI270
#undef USE_ACCGYRO_SPI_BMI323
#undef USE_ACCGYRO_SPI_BMI088
#undef USE_ACC_SPI_ICM42605
#undef USE_GYRO_SPI_ICM42605

#undef USE_BARO_MS5611
#undef USE_BARO_SPI_MS5611
#undef USE_BARO_BMP085
#undef USE_BARO_BMP280
#undef USE_BARO_SPI_BMP280
#undef USE_BARO_BMP388
#undef USE_BARO_SPI_BMP388
#undef USE_BARO_LPS
#undef USE_BARO_SPI_LPS
#undef USE_BARO_QMP6988
#undef USE_BARO_SPI_QMP6988
#undef USE_BARO_BMP581
#undef USE_BARO_SPI_BMP581

#undef USE_MAG_HMC5883
#undef USE_MAG_SPI_HMC5883
#undef USE_MAG_LIS3MDL
#undef USE_MAG_AK8963
#undef USE_MAG_MPU925X_AK8963
#undef USE_MAG_SPI_AK8963
#undef USE_MAG_AK8975

// Both official boards use W25N02KV; USE_FLASH_W25N01G also detects W25N02KV.
// Keep FLASHFS/LOOP/TOOLS, W25N, USB MSC/EMFAT; remove SD card and NOR/stacked alternatives.
#undef USE_SDCARD
#undef USE_SDCARD_SPI
#undef USE_SDCARD_SDIO
#undef USE_FLASH_M25P16
#undef USE_FLASH_W25M
#undef USE_FLASH_W25M512
#undef USE_FLASH_W25M02G
#undef USE_FLASH_W25Q128FV

// Phase 2: CRSF/ELRS and Spektrum DSM/SRXL/SRXL2 remain.
// Retain MSP receiver/input, SBus output and peripheral bus masters;
// SmartPort transmit primitives are shared with S.Port ESC peripherals.
#undef USE_PPM
#undef USE_PWM
#undef USE_SERIALRX_GHST
#undef USE_SERIALRX_IBUS
#undef USE_SERIALRX_IBUS2
#undef USE_SERIALRX_SBUS
#undef USE_SERIALRX_SUMD
#undef USE_SERIALRX_SUMH
#undef USE_SERIALRX_XBUS
#undef USE_SERIALRX_JETIEXBUS
#undef USE_SERIALRX_FPORT
#undef USE_SERIALRX_FBUS
#ifdef USE_SBUS_OUTPUT
#define USE_SBUS_CHANNELS
#endif
#undef USE_TELEMETRY_GHST
#undef USE_TELEMETRY_FRSKY_HUB
#undef USE_TELEMETRY_HOTT
#undef USE_TELEMETRY_IBUS
#undef USE_TELEMETRY_IBUS2
#undef USE_TELEMETRY_IBUS_EXTENDED
#undef USE_TELEMETRY_JETIEXBUS
#undef USE_TELEMETRY_LTM
#undef USE_TELEMETRY_MAVLINK
#undef USE_TELEMETRY_SBUS
#undef USE_TELEMETRY_SBUS2

// Phase 3: no on-screen menus or addressable LED strip.
// Leave onboard LED, pinio, all ESC drivers/programming, and rescue intact.
#undef USE_CMS
#undef USE_EXTENDED_CMS_MENUS
#undef USE_MSP_DISPLAYPORT
#undef USE_OSD_OVER_MSP_DISPLAYPORT
#undef USE_LED_STRIP
#undef USE_LED_STRIP_STATUS_MODE
