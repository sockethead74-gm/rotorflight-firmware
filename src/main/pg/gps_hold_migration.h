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
    c.pos_kp=h.old_pos_kp;
    c.vel_kp=h.old_vel_kp;
    c.vel_ki=h.old_vel_ki;
    c.vel_kd=h.old_vel_kd;
    c.vel_z_kp=h.old_vel_z_kp;
    c.vel_z_ki=h.old_vel_z_ki;
    c.vel_z_kd=h.old_vel_z_kd;
    c.braking_accel_max=(h.old_braking_accel_max+50U)/100U;
    c.braking_accel_min=(h.old_braking_accel_min+50U)/100U;
    c.slew_accel=(h.old_slew_accel+50U)/100U;
    c.braking_time_ms=h.old_braking_time_ms;
    c.settle_ms=h.old_settle_ms;
    c.max_angular_rate=h.old_max_angular_rate;
    c.max_angular_accel=h.old_max_angular_accel;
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
    c.max_horz_slew_velocity=(h.slew_max_speed_x10+5U)/10U;
    c.brake_exit_velocity_x_10=h.old_brake_exit_speed==30 ? 6 : (h.old_brake_exit_speed+5U)/10U;
    // Rounding nonzero legacy values to whole units must not turn them off.
    if (!c.braking_accel_max && h.old_braking_accel_max) c.braking_accel_max=1;
    if (!c.slew_accel && h.old_slew_accel) c.slew_accel=1;
    if (!c.brake_exit_velocity_x_10 && h.old_brake_exit_speed) c.brake_exit_velocity_x_10=1;
    if (vertical && verticalSize == sizeof(gpsHoldV03Vertical_t)) {
        gpsHoldV03Vertical_t v; memcpy(&v,vertical,sizeof(v));
        c.max_vert_slew_velocity=(v.move_speed_x10+5U)/10U;
        c.min_vert_slew_velocity_x_10=v.min_move_speed;
        c.collective_deadband_x_10=v.deadband;
        if (c.max_vert_slew_velocity && c.min_vert_slew_velocity_x_10>10U*c.max_vert_slew_velocity)
            c.min_vert_slew_velocity_x_10=10U*c.max_vert_slew_velocity;
    }
    if (!gpsHoldConfigValid(&c,maxAux)) return false;
    *result=c;
    return true;
}
