/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#pragma once
#include "pg/pg.h"
typedef struct {
    uint8_t reserved_enabled; // preserve legacy PG layout
    uint16_t gps_delay_ms;
    uint16_t reserved_velocity_noise;
    int16_t declination_deg;
    // Append only: pgLoad resets to defaults then copies the old prefix.
    uint8_t position_p, position_i, position_d, position_a, max_angle;
    uint8_t reserved_v07b_padding; // preserve old PG size and ignore old padding
    uint8_t bench_enable; // disarmed-only, explicit opt-in
    uint8_t reserved_v08_padding; // do not inherit old struct padding as permission
    uint8_t reserved_flight_enable; // preserve legacy PG layout
    uint8_t reserved_v09_padding;
    uint8_t brake_max_angle, slew_deadband;
    uint16_t brake_exit_speed, legacy_slew_max_speed; // legacy slew speed in cm/s
    uint8_t aux;
    uint16_t aux_min_us, aux_max_us;
#ifdef USE_3D_HOLD
    uint16_t hold3d_baro_drift_tau_s; // zero disables slow GPS correction
    uint8_t hold3d_active;
    uint8_t hold3d_upright_only;
    uint8_t hold3d_vertical_only;
    uint8_t hold3d_hover_adapt;
    uint16_t hold3d_pos_kp;
    uint16_t hold3d_vel_kp;
    uint16_t hold3d_vel_ki;
    uint16_t hold3d_vel_kd;
    uint16_t hold3d_vel_z_kp;
    uint16_t hold3d_vel_z_ki;
    uint16_t hold3d_vel_z_kd;
    uint16_t hold3d_slew_accel;
    uint16_t hold3d_braking_accel_max;
    uint16_t hold3d_max_angular_rate;
    uint16_t hold3d_max_angular_accel;
    uint16_t hold3d_align_collective_start_deg;
    uint16_t hold3d_align_collective_full_deg;
    uint16_t hold3d_min_rpm;
    uint16_t hold3d_brake_exit_speed;
    uint16_t hold3d_settle_ms;
    uint16_t hold3d_engage_ms;
    uint16_t hold3d_hover_pitch; // symmetric magnitude, tenths of a degree
    uint16_t reserved_hold3d_hover_inv; // retain parameter-group offsets
    int16_t reserved_hold3d_min_pitch; // retain parameter-group offsets
    int16_t reserved_hold3d_max_pitch;
#endif
    uint16_t slew_max_speed_x10; // tenths of m/s
#ifdef USE_3D_HOLD
    uint16_t hold3d_braking_accel_min; // append: preserve v0.2 EEPROM prefix
    uint16_t hold3d_braking_time_ms;
#endif
} posholdShadowConfig_t;
PG_DECLARE(posholdShadowConfig_t, posholdShadowConfig);


