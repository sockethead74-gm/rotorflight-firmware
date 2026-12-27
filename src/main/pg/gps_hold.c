// GPL-3.0-or-later.
#include "platform.h"
#ifdef USE_GPS_HOLD
#include "pg/pg_ids.h"
#include "pg/gps_hold.h"
PG_REGISTER_WITH_RESET_TEMPLATE(gpsHoldConfig_t, gpsHoldConfig, PG_GPS_HOLD, 2);
PG_RESET_TEMPLATE(gpsHoldConfig_t, gpsHoldConfig,
    .active=0,
    .upright_only=1,
    .vertical_only=0,
    .aux_channel=0,
    .aux_min_us=1700,
    .aux_max_us=2100,
    .min_rpm=1000,
    .sensor_delay_ms=200,
    .declination_deg=0,
    .baro_drift_tau_s=0,
    .pos_kp=100,
    .vel_kp=200,
    .vel_ki=60,
    .vel_kd=26,
    .vel_z_kp=150,
    .vel_z_ki=196,
    .vel_z_kd=0,
    .braking_accel_max=10,
    .braking_accel_min=2,
    .slew_accel=3,
    .braking_time_ms=1000,
    .brake_exit_velocity_x_10=6,
    .settle_ms=300,
    .max_angular_rate=300,
    .max_angular_accel=1500,
    .max_horz_slew_velocity=7,
    .max_vert_slew_velocity=5,
    .min_vert_slew_velocity_x_10=3,
    .hover_pitch_x_10=50,
    .align_collective_start_deg=45,
    .align_collective_full_deg=15,
    .engage_ms=200,
    .collective_deadband_x_10=30,
    .cyclic_deadband_pct=2,
    .jerk=50,
    .d_filter_ms=50,
    .tilt_low_deg=45,
    .tilt_low_speed=7,
    .tilt_high_speed=13,
    .airflow_comp_pct=100,
    .rotor_radius_mm=250
);
#endif

