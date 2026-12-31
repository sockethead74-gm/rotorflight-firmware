// GPL-3.0-or-later. Read-only decoding of retired v0.3 EEPROM records.
#pragma once
#include <string.h>
#include "pg/gps_hold.h"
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
    uint16_t old_baro_drift_tau_s; // zero disables slow GPS correction
    uint8_t old_active;
    uint8_t old_upright_only;
    uint8_t old_vertical_only;
    uint8_t old_hover_adapt;
    uint16_t old_pos_kp;
    uint16_t old_vel_kp;
    uint16_t old_vel_ki;
    uint16_t old_vel_kd;
    uint16_t old_vel_z_kp;
    uint16_t old_vel_z_ki;
    uint16_t old_vel_z_kd;
    uint16_t old_slew_accel;
    uint16_t old_braking_accel_max;
    uint16_t old_max_angular_rate;
    uint16_t old_max_angular_accel;
    uint16_t old_align_collective_start_deg;
    uint16_t old_align_collective_full_deg;
    uint16_t old_min_rpm;
    uint16_t old_brake_exit_speed;
    uint16_t old_settle_ms;
    uint16_t old_engage_ms;
    uint16_t old_hover_pitch; // symmetric magnitude, tenths of a degree
    uint16_t reserved_old_hover_inv; // retain parameter-group offsets
    int16_t reserved_old_min_pitch; // retain parameter-group offsets
    int16_t reserved_old_max_pitch;
    uint16_t slew_max_speed_x10; // tenths of m/s
    uint16_t old_braking_accel_min; // append: preserve v0.2 EEPROM prefix
    uint16_t old_braking_time_ms;
} gpsHoldV03Config_t;
typedef struct gpsHoldV03Vertical_s {
    uint16_t engage_ms;    // entry blend duration in milliseconds
    uint16_t hover_pitch; // nominal upright hover feedforward, tenths of a degree
    uint16_t min_rpm;     // user-verified minimum operating headspeed; 0 disables
    uint16_t kp, ki, kd;  // hundredths of physical-unit gains
    uint16_t altitude_kp; // hundredths of 1/s
    uint16_t max_v;       // cm/s
    uint8_t aux;          // 1-indexed AUX channel, 0 disables
    uint8_t max_tilt_deg; // upright inclination limit
    uint16_t aux_min_us, aux_max_us;
    int16_t min_pitch;    // tenths of a degree, signed
    uint16_t deadband;    // tenths of a degree either side of captured neutral
    uint16_t legacy_move_speed; // cm/s, retained for older EEPROM layouts
    uint8_t tilt_comp;    // percent
    uint8_t reserved_v02_padding; // old PG ended at offset 30
    uint8_t min_move_speed; // tenths of m/s; append after legacy padding
    uint16_t move_speed_x10; // tenths of m/s, symmetric
} gpsHoldV03Vertical_t;


static inline bool gpsHoldMigrateV03(gpsHoldConfig_t *result, const void *native, size_t nativeSize,
                                    const void *vertical, size_t verticalSize, unsigned maxAux)
{
    if (nativeSize != sizeof(gpsHoldV03Config_t)) return false;
    gpsHoldV03Config_t h; memcpy(&h,native,sizeof(h));
    gpsHoldConfig_t c=gpsHoldDefaults();
    c.active=h.old_active;
    c.upright_only=h.old_upright_only;
    c.vertical_only=h.old_vertical_only;
    c.min_rpm=h.old_min_rpm;
    c.baro_drift_tau_s=h.old_baro_drift_tau_s;
    c.braking_accel_max_x10=(h.old_braking_accel_max+5U)/10U;
    c.braking_accel_min_x10=(h.old_braking_accel_min+5U)/10U;
    c.slew_horz_accel_x10=(h.old_slew_accel+5U)/10U;
    c.braking_time_ms=h.old_braking_time_ms;
    c.settle_ms=h.old_settle_ms;
    c.max_angular_rate_x10=h.old_max_angular_rate*10U;
    c.max_angular_accel_x10=h.old_max_angular_accel*10U;
    c.align_collective_start_deg=h.old_align_collective_start_deg;
    c.align_collective_full_deg=h.old_align_collective_full_deg;
    c.engage_ms=h.old_engage_ms;
    c.aux_channel=h.aux;
    c.aux_min_us=h.aux_min_us;
    c.aux_max_us=h.aux_max_us;
    c.sensor_delay_ms=h.gps_delay_ms;
    c.declination_deg=h.declination_deg;
    c.cyclic_deadband_pct=h.slew_deadband;
    c.hover_pitch_x_10=h.old_hover_pitch;
    c.max_horz_slew_velocity_x10=h.slew_max_speed_x10;
    c.brake_exit_velocity_x_10=h.old_brake_exit_speed==30 ? 6 : (h.old_brake_exit_speed+5U)/10U;
    // Rounding nonzero legacy values to whole units must not turn them off.
    if (!c.braking_accel_max_x10 && h.old_braking_accel_max) c.braking_accel_max_x10=10;
    if (!c.slew_horz_accel_x10 && h.old_slew_accel) c.slew_horz_accel_x10=10;
    if (!c.brake_exit_velocity_x_10 && h.old_brake_exit_speed) c.brake_exit_velocity_x_10=1;
    if (vertical && verticalSize == sizeof(gpsHoldV03Vertical_t)) {
        gpsHoldV03Vertical_t v; memcpy(&v,vertical,sizeof(v));
        c.max_vert_slew_velocity_x10=v.move_speed_x10;
        c.min_vert_slew_velocity_x_10=v.min_move_speed;
        c.collective_deadband_x_10=v.deadband;
        if (c.max_vert_slew_velocity_x10 && c.min_vert_slew_velocity_x_10>c.max_vert_slew_velocity_x10)
            c.min_vert_slew_velocity_x_10=c.max_vert_slew_velocity_x10;
    }
    if (!gpsHoldConfigValid(&c,maxAux)) return false;
    *result=c;
    return true;
}


typedef struct {
    uint8_t active;
    uint8_t upright_only;
    uint8_t vertical_only;
    uint8_t aux_channel;
    uint16_t aux_min_us;
    uint16_t aux_max_us;
    uint16_t min_rpm;
    uint16_t sensor_delay_ms;
    int16_t declination_deg;
    uint16_t baro_drift_tau_s;
    uint16_t pos_kp;
    uint16_t vel_kp;
    uint16_t vel_ki;
    uint16_t vel_kd;
    uint16_t vel_z_kp;
    uint16_t vel_z_ki;
    uint16_t vel_z_kd;
    uint16_t braking_accel_max;
    uint16_t braking_accel_min;
    uint16_t slew_accel;
    uint16_t braking_time_ms;
    uint16_t brake_exit_velocity_x_10;
    uint16_t settle_ms;
    uint16_t max_angular_rate;
    uint16_t max_angular_accel;
    uint16_t max_horz_slew_velocity;
    uint16_t max_vert_slew_velocity;
    uint16_t min_vert_slew_velocity_x_10;
    uint16_t hover_pitch_x_10;
    uint16_t align_collective_start_deg;
    uint16_t align_collective_full_deg;
    uint16_t engage_ms;
    uint16_t collective_deadband_x_10;
    uint16_t cyclic_deadband_pct;
    uint16_t jerk; // m/s^3; appended, preserving v0.4 PG v2 prefix
    uint16_t d_filter_ms;
    uint16_t tilt_low_deg;
    uint16_t tilt_low_speed;
    uint16_t tilt_high_speed;
    uint16_t airflow_comp_pct;
    uint16_t rotor_radius_mm;
} gpsHoldV2Config_t;
static inline bool gpsHoldMigrateV2(gpsHoldConfig_t *result,const void *native,size_t nativeSize,unsigned maxAux) {
    if (nativeSize!=sizeof(gpsHoldV2Config_t) && nativeSize!=offsetof(gpsHoldV2Config_t,jerk) && nativeSize!=offsetof(gpsHoldV2Config_t,d_filter_ms)) return false;
    gpsHoldV2Config_t v;
    v=(gpsHoldV2Config_t){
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
        .rotor_radius_mm=250,
    };
    memcpy(&v,native,nativeSize);
    gpsHoldConfig_t c=gpsHoldDefaults();
    c.active=v.active;
    c.upright_only=v.upright_only;
    c.vertical_only=v.vertical_only;
    c.aux_channel=v.aux_channel;
    c.aux_min_us=v.aux_min_us;
    c.aux_max_us=v.aux_max_us;
    c.min_rpm=v.min_rpm;
    c.sensor_delay_ms=v.sensor_delay_ms;
    c.declination_deg=v.declination_deg;
    c.baro_drift_tau_s=v.baro_drift_tau_s;
    c.braking_accel_max_x10=v.braking_accel_max*10U;
    c.braking_accel_min_x10=v.braking_accel_min*10U;
    c.slew_horz_accel_x10=v.slew_accel*10U;
    c.braking_time_ms=v.braking_time_ms;
    c.brake_exit_velocity_x_10=v.brake_exit_velocity_x_10;
    c.settle_ms=v.settle_ms;
    c.max_angular_rate_x10=v.max_angular_rate*10U;
    c.max_angular_accel_x10=v.max_angular_accel*10U;
    c.max_horz_slew_velocity_x10=v.max_horz_slew_velocity*10U;
    c.max_vert_slew_velocity_x10=v.max_vert_slew_velocity*10U;
    c.min_vert_slew_velocity_x_10=v.min_vert_slew_velocity_x_10;
    c.hover_pitch_x_10=v.hover_pitch_x_10;
    c.align_collective_start_deg=v.align_collective_start_deg;
    c.align_collective_full_deg=v.align_collective_full_deg;
    c.engage_ms=v.engage_ms;
    c.collective_deadband_x_10=v.collective_deadband_x_10;
    c.cyclic_deadband_pct=v.cyclic_deadband_pct;
    c.braking_jerk_x10=v.jerk*10U;
    c.tilt_low_deg=v.tilt_low_deg;
    c.tilt_low_speed_x10=v.tilt_low_speed*10U;
    c.tilt_high_speed_x10=v.tilt_high_speed*10U;
    c.airflow_comp_pct=v.airflow_comp_pct;
    c.rotor_radius_mm=v.rotor_radius_mm;
    if (!gpsHoldConfigValid(&c,maxAux)) return false;
    *result=c; return true;
}

typedef struct {
    uint8_t active;
    uint8_t upright_only;
    uint8_t vertical_only;
    uint8_t aux_channel;
    uint16_t aux_min_us;
    uint16_t aux_max_us;
    uint16_t min_rpm;
    uint16_t sensor_delay_ms;
    int16_t declination_deg;
    uint16_t baro_drift_tau_s;
    uint16_t pos_kp;
    uint16_t vel_kp;
    uint16_t vel_ki;
    uint16_t vel_kd;
    uint16_t vel_z_kp;
    uint16_t vel_z_ki;
    uint16_t vel_z_kd;
    uint16_t braking_accel_max_x10;
    uint16_t braking_accel_min_x10;
    uint16_t slew_accel_x10;
    uint16_t braking_time_ms;
    uint16_t brake_exit_velocity_x_10;
    uint16_t settle_ms;
    uint16_t max_angular_rate;
    uint16_t max_angular_accel;
    uint16_t max_horz_slew_velocity;
    uint16_t max_vert_slew_velocity;
    uint16_t min_vert_slew_velocity_x_10;
    uint16_t hover_pitch_x_10;
    uint16_t align_collective_start_deg;
    uint16_t align_collective_full_deg;
    uint16_t engage_ms;
    uint16_t collective_deadband_x_10;
    uint16_t cyclic_deadband_pct;
    uint32_t braking_jerk_x10; // tenths of m/s^3
    uint16_t d_filter_ms;
    uint16_t tilt_low_deg;
    uint16_t tilt_low_speed;
    uint16_t tilt_high_speed;
    uint16_t airflow_comp_pct;
    uint16_t rotor_radius_mm;
    uint16_t slew_decel_x10;
    uint16_t slew_accel_time_x10;
    uint16_t slew_decel_time_x10;
    uint16_t slew_accel_jerk_x10;
    uint16_t slew_decel_jerk_x10;
    uint16_t accel_ff_pct;
} gpsHoldV3Config_t;

static inline bool gpsHoldMigrateV3(gpsHoldConfig_t *result,const void *native,size_t nativeSize,unsigned maxAux) {
    if(nativeSize!=sizeof(gpsHoldV3Config_t)) return false;
    gpsHoldV3Config_t v; memcpy(&v,native,sizeof(v));
    gpsHoldConfig_t c=gpsHoldDefaults();
    c.active=v.active;
    c.upright_only=v.upright_only;
    c.vertical_only=v.vertical_only;
    c.aux_channel=v.aux_channel;
    c.aux_min_us=v.aux_min_us;
    c.aux_max_us=v.aux_max_us;
    c.min_rpm=v.min_rpm;
    c.sensor_delay_ms=v.sensor_delay_ms;
    c.declination_deg=v.declination_deg;
    c.baro_drift_tau_s=v.baro_drift_tau_s;
    c.braking_accel_max_x10=v.braking_accel_max_x10;
    c.braking_accel_min_x10=v.braking_accel_min_x10;
    c.slew_horz_accel_x10=v.slew_accel_x10;
    c.braking_time_ms=v.braking_time_ms;
    c.brake_exit_velocity_x_10=v.brake_exit_velocity_x_10;
    c.settle_ms=v.settle_ms;
    c.max_angular_rate_x10=v.max_angular_rate*10U;
    c.max_angular_accel_x10=v.max_angular_accel*10U;
    c.max_horz_slew_velocity_x10=v.max_horz_slew_velocity*10U;
    c.max_vert_slew_velocity_x10=v.max_vert_slew_velocity*10U;
    c.min_vert_slew_velocity_x_10=v.min_vert_slew_velocity_x_10;
    c.hover_pitch_x_10=v.hover_pitch_x_10;
    c.align_collective_start_deg=v.align_collective_start_deg;
    c.align_collective_full_deg=v.align_collective_full_deg;
    c.engage_ms=v.engage_ms;
    c.collective_deadband_x_10=v.collective_deadband_x_10;
    c.cyclic_deadband_pct=v.cyclic_deadband_pct;
    c.braking_jerk_x10=v.braking_jerk_x10;
    c.tilt_low_deg=v.tilt_low_deg;
    c.tilt_low_speed_x10=v.tilt_low_speed*10U;
    c.tilt_high_speed_x10=v.tilt_high_speed*10U;
    c.airflow_comp_pct=v.airflow_comp_pct;
    c.rotor_radius_mm=v.rotor_radius_mm;
    c.slew_horz_decel_x10=v.slew_decel_x10;
    c.slew_horz_accel_time_x10=v.slew_accel_time_x10;
    c.slew_horz_decel_time_x10=v.slew_decel_time_x10;
    c.slew_horz_accel_jerk_x10=v.slew_accel_jerk_x10;
    c.slew_horz_decel_jerk_x10=v.slew_decel_jerk_x10;
    c.accel_ff_pct=v.accel_ff_pct;
    if (!gpsHoldConfigValid(&c,maxAux)) return false;
    *result=c; return true;
}

typedef struct {
    uint8_t active;
    uint8_t upright_only;
    uint8_t vertical_only;
    uint8_t aux_channel;
    uint16_t aux_min_us;
    uint16_t aux_max_us;
    uint16_t min_rpm;
    uint16_t sensor_delay_ms;
    int16_t declination_deg;
    uint16_t baro_drift_tau_s;
    uint16_t pos_kp;
    uint16_t vel_kp;
    uint16_t vel_ki;
    uint16_t vel_kd;
    uint16_t vel_z_kp;
    uint16_t vel_z_ki;
    uint16_t vel_z_kd;
    uint16_t braking_accel_max_x10;
    uint16_t braking_accel_min_x10;
    uint16_t slew_horz_accel_x10;
    uint16_t braking_time_ms;
    uint16_t brake_exit_velocity_x_10;
    uint16_t settle_ms;
    uint16_t max_angular_rate_x10;
    uint16_t max_angular_accel_x10;
    uint16_t max_horz_slew_velocity_x10;
    uint16_t max_vert_slew_velocity_x10;
    uint16_t min_vert_slew_velocity_x_10;
    uint16_t hover_pitch_x_10;
    uint16_t align_collective_start_deg;
    uint16_t align_collective_full_deg;
    uint16_t engage_ms;
    uint16_t collective_deadband_x_10;
    uint16_t cyclic_deadband_pct;
    uint32_t braking_jerk_x10; // tenths of m/s^3
    uint16_t d_filter_ms;
    uint16_t tilt_low_deg;
    uint32_t tilt_low_speed_x10;
    uint32_t tilt_high_speed_x10;
    uint16_t airflow_comp_pct;
    uint16_t rotor_radius_mm;
    uint16_t slew_horz_decel_x10;
    uint16_t slew_horz_accel_time_x10;
    uint16_t slew_horz_decel_time_x10;
    uint16_t slew_horz_accel_jerk_x10;
    uint16_t slew_horz_decel_jerk_x10;
    uint16_t accel_ff_pct;
    uint16_t slew_vert_accel_x10;
    uint16_t slew_vert_decel_x10;
    uint16_t slew_vert_accel_time_x10;
    uint16_t slew_vert_decel_time_x10;
    uint16_t slew_vert_accel_jerk_x10;
    uint16_t slew_vert_decel_jerk_x10;
} gpsHoldV4Config_t;

static inline bool gpsHoldMigrateV4(gpsHoldConfig_t *result,const void *native,size_t nativeSize,unsigned maxAux) {
    if(nativeSize!=sizeof(gpsHoldV4Config_t)) return false;
    _Static_assert(sizeof(gpsHoldV4Config_t)==offsetof(gpsHoldConfig_t,override_pct),"V4 layout");
    _Static_assert(offsetof(gpsHoldV4Config_t,braking_accel_max_x10)==offsetof(gpsHoldConfig_t,braking_accel_max_x10),"V4 motion layout");
    _Static_assert(offsetof(gpsHoldV4Config_t,d_filter_ms)==offsetof(gpsHoldConfig_t,integral_accel_max_x10),"V4 I layout");
    gpsHoldConfig_t defaults=gpsHoldDefaults(),c=defaults;
    memcpy(&c,native,sizeof(gpsHoldV4Config_t));
    c.slew_tracking_tolerance_pct=defaults.slew_tracking_tolerance_pct;
    c.radial_kp_x100=defaults.radial_kp_x100;
    c.radial_ki_x100=defaults.radial_ki_x100;
    c.radial_kd_x100=defaults.radial_kd_x100;
    c.axial_kp_x100=defaults.axial_kp_x100;
    c.axial_ki_x100=defaults.axial_ki_x100;
    c.axial_kd_x100=defaults.axial_kd_x100;
    c.integral_accel_max_x10=defaults.integral_accel_max_x10;
    if (!gpsHoldConfigValid(&c,maxAux)) return false;
    *result=c; return true;
}

