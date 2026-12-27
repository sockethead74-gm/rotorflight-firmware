/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#include "platform.h"
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#include "pg/pg_ids.h"
#include "pg/poshold_shadow.h"
PG_REGISTER_WITH_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig, PG_POSHOLD_SHADOW_CONFIG, 1);
#ifdef USE_3D_HOLD
#define HOLD3D_DRIFT_DEFAULT .hold3d_baro_drift_tau_s = 0, \
    .hold3d_active = 0, \
    .hold3d_upright_only = 1, \
    .hold3d_vertical_only = 0, \
    .hold3d_hover_adapt = 0, \
    .hold3d_pos_kp = 100, \
    .hold3d_vel_kp = 200, \
    .hold3d_vel_ki = 10, \
    .hold3d_vel_kd = 26, \
    .hold3d_vel_z_kp = 588, \
    .hold3d_vel_z_ki = 196, \
    .hold3d_vel_z_kd = 0, \
    .hold3d_slew_accel = 300, \
    .hold3d_braking_accel_max = 1000, \
    .hold3d_braking_accel_min = 200, \
    .hold3d_braking_time_ms = 1000, \
    .hold3d_max_angular_rate = 300, \
    .hold3d_max_angular_accel = 1500, \
    .hold3d_align_collective_start_deg = 45, \
    .hold3d_align_collective_full_deg = 15, \
    .hold3d_min_rpm = 1000, \
    .hold3d_brake_exit_speed = 30, \
    .hold3d_settle_ms = 300, \
    .hold3d_engage_ms = 200, \
    .hold3d_hover_pitch = 50,
#else
#define HOLD3D_DRIFT_DEFAULT
#endif
PG_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig,
    .gps_delay_ms = 200,
    .declination_deg = 0,
    .position_p = 30,
    .position_i = 30,
    .position_d = 10,
    .position_a = 10,
    .max_angle = 25,
    .bench_enable = 0,
    .brake_max_angle = 45,
    .brake_exit_speed = 20,
    .legacy_slew_max_speed = 650,
    .slew_max_speed_x10 = 65,
    .slew_deadband = 2,
    HOLD3D_DRIFT_DEFAULT
    .aux = 0, .aux_min_us = 1700, .aux_max_us = 2100
);
#endif


