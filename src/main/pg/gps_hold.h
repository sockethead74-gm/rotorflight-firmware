// GPL-3.0-or-later. GPS Hold v0.11 settings; integer CLI storage, SI controller internals.
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#ifndef GPS_HOLD_CONFIG_HOST_TEST
#include "pg/pg.h"
#endif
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
    uint16_t slew_tracking_tolerance_pct;
    uint16_t radial_kp_x100;
    uint16_t radial_ki_x100;
    uint16_t radial_kd_x100;
    uint16_t axial_kp_x100;
    uint16_t axial_ki_x100;
    uint16_t axial_kd_x100;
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
    uint16_t integral_accel_max_x10;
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
    // v0.13 append-only settings; keep PG version 5 to preserve the v0.12 prefix.
    uint8_t override_pct;
    uint8_t waypoint_aux_channel;
    uint16_t waypoint_aux_min_us;
    uint16_t waypoint_aux_max_us;
    int16_t waypoint_forward_x10;
    int16_t waypoint_right_x10;
    int16_t waypoint_up_x10;
    uint16_t waypoint_velocity_x10;
    uint16_t waypoint_position_tolerance_cm;
    uint16_t waypoint_velocity_tolerance_x10;
    uint16_t reserved_v13_padding; // preserve the full 128-byte PG5 prefix
    uint16_t drag_x_pct, drag_y_pct, drag_z_pct; // percent of weight at 20 m/s
    uint16_t reserved_v14_padding;
    uint16_t waypoint_arm_min_us, waypoint_arm_max_us;
    uint8_t waypoint_bench_test;
    uint8_t reserved_v16_padding[3];
    uint8_t waypoint_auto_yaw;
    uint16_t waypoint_yaw_p_x100, waypoint_yaw_max_rate, waypoint_heading_tolerance;
    uint16_t min_brake_speed_x10, max_entry_angle_deg, thrust_trim_gain_pct; // v0.19 path braking
} gpsHoldConfig_t;
_Static_assert(offsetof(gpsHoldConfig_t,drag_x_pct)==128,"PG5 v0.13 prefix");
_Static_assert(offsetof(gpsHoldConfig_t,waypoint_arm_min_us)==136,"PG5 v0.14 prefix");
_Static_assert(offsetof(gpsHoldConfig_t,waypoint_bench_test)==140,"PG5 v0.15 prefix");
_Static_assert(offsetof(gpsHoldConfig_t,waypoint_auto_yaw)==144,"PG5 v0.16 prefix");
_Static_assert(offsetof(gpsHoldConfig_t,min_brake_speed_x10)==152,"PG5 v0.17 prefix");
#ifndef GPS_HOLD_CONFIG_HOST_TEST
PG_DECLARE(gpsHoldConfig_t, gpsHoldConfig);
#endif

// GPS acquisition is a pre-arm requirement only when an AUX is assigned.
static inline bool gpsHoldArmingBlocked(const gpsHoldConfig_t *c, bool fixHealthy) {
    return c->aux_channel != 0 && !fixHealthy;
}

static inline bool gpsHoldOverrideTriggered(const gpsHoldConfig_t *c,const float deflection[4]) {
    if(!c->override_pct) return false;
    const float threshold=1.0f-(float)c->override_pct*0.01f;
    for(unsigned axis=0;axis<4;axis++)
        if((deflection[axis]>=threshold && deflection[axis]>0) || (deflection[axis]<=-threshold && deflection[axis]<0)) return true;
    return false;
}

static inline bool gpsHoldConfigValid(const gpsHoldConfig_t *c, unsigned maxAux) {
    return c->active<=1 && c->waypoint_bench_test<=1 && c->waypoint_auto_yaw<=1 &&
        c->waypoint_yaw_p_x100>=1 && c->waypoint_yaw_p_x100<=1000 &&
        c->waypoint_yaw_max_rate>=1 && c->waypoint_yaw_max_rate<=500 &&
        c->waypoint_heading_tolerance>=1 && c->waypoint_heading_tolerance<=45 &&
        c->min_brake_speed_x10>=10 && c->min_brake_speed_x10<=200 &&
        c->max_entry_angle_deg<=80 && c->thrust_trim_gain_pct<=300 &&
        c->upright_only<=1 &&
        c->vertical_only<=1 &&
        c->aux_channel<=maxAux &&
        c->aux_min_us>=900 &&
        c->aux_min_us<=2100 &&
        c->aux_max_us>=900 &&
        c->aux_max_us<=2100 &&
        c->min_rpm>=1 &&
        c->min_rpm<=6000 &&
        c->sensor_delay_ms<=300 &&
        c->declination_deg>=-180 &&
        c->declination_deg<=180 &&
        c->baro_drift_tau_s<=600 &&
        c->slew_tracking_tolerance_pct<=100 &&
        c->radial_kp_x100>=1 &&
        c->radial_kp_x100<=1000 &&
        c->radial_ki_x100<=1000 &&
        c->radial_kd_x100<=1000 &&
        c->axial_kp_x100>=1 &&
        c->axial_kp_x100<=1000 &&
        c->axial_ki_x100<=1000 &&
        c->axial_kd_x100<=1000 &&
        c->integral_accel_max_x10<=1000 &&
        c->braking_accel_max_x10>=10 &&
        c->braking_accel_max_x10<=1000 &&
        c->braking_accel_min_x10<=1000 &&
        c->slew_horz_accel_x10>=10 &&
        c->slew_horz_accel_x10<=1000 &&
        c->braking_time_ms>=1 &&
        c->brake_exit_velocity_x_10>=1 &&
        c->brake_exit_velocity_x_10<=20 &&
        c->settle_ms>=5 &&
        c->settle_ms<=3000 &&
        c->max_angular_rate_x10>=10 &&
        c->max_angular_rate_x10<=5000 &&
        c->max_angular_accel_x10>=10 &&
        c->max_angular_accel_x10<=50000 &&
        c->max_horz_slew_velocity_x10>=10 &&
        c->max_horz_slew_velocity_x10<=200 &&
        c->max_vert_slew_velocity_x10<=50 &&
        c->min_vert_slew_velocity_x_10<=50 &&
        c->hover_pitch_x_10>=1 &&
        c->hover_pitch_x_10<=200 &&
        c->align_collective_start_deg>=1 &&
        c->align_collective_start_deg<=90 &&
        c->align_collective_full_deg<=89 &&
        c->engage_ms<=3000 &&
        c->collective_deadband_x_10>=1 &&
        c->collective_deadband_x_10<=50 &&
        c->cyclic_deadband_pct<=25 &&
        c->braking_jerk_x10>=10 && c->braking_jerk_x10<=655350 &&
        c->slew_horz_decel_x10<=1000 &&
        c->slew_horz_accel_time_x10<=1000 &&
        c->slew_horz_decel_time_x10<=1000 &&
        c->slew_horz_accel_jerk_x10<=1000 &&
        c->slew_horz_decel_jerk_x10<=1000 &&
        c->accel_ff_pct<=1000 &&
        c->slew_vert_accel_x10<=1000 &&
        c->slew_vert_decel_x10<=1000 &&
        c->slew_vert_accel_time_x10<=1000 &&
        c->slew_vert_decel_time_x10<=1000 &&
        c->slew_vert_accel_jerk_x10<=1000 &&
        c->slew_vert_decel_jerk_x10<=1000 &&


        c->tilt_low_deg<=90 && c->tilt_low_speed_x10<=655340U && c->tilt_high_speed_x10>=10U && c->tilt_high_speed_x10<=655350U && c->tilt_low_speed_x10<c->tilt_high_speed_x10 &&
        c->drag_x_pct<=100 && c->drag_y_pct<=100 && c->drag_z_pct<=100 &&
        c->airflow_comp_pct<=100 && c->rotor_radius_mm>0 &&
        c->aux_min_us<c->aux_max_us &&
        c->override_pct<=100 &&
        c->waypoint_aux_channel<=maxAux &&
        c->waypoint_aux_min_us>=900 && c->waypoint_aux_min_us<=2100 &&
        c->waypoint_aux_max_us>=900 && c->waypoint_aux_max_us<=2100 &&
        c->waypoint_aux_min_us<c->waypoint_aux_max_us &&
        c->waypoint_arm_min_us>=900 && c->waypoint_arm_max_us<=2100 &&
        c->waypoint_arm_min_us<c->waypoint_arm_max_us &&
        (!c->waypoint_aux_channel || c->waypoint_arm_max_us<c->waypoint_aux_min_us || c->waypoint_aux_max_us<c->waypoint_arm_min_us) &&
        c->waypoint_forward_x10>=-5000 && c->waypoint_forward_x10<=5000 &&
        c->waypoint_right_x10>=-5000 && c->waypoint_right_x10<=5000 &&
        c->waypoint_up_x10>=-5000 && c->waypoint_up_x10<=5000 &&
        c->waypoint_velocity_x10>=1 && c->waypoint_velocity_x10<=200 &&
        c->waypoint_position_tolerance_cm>=10 && c->waypoint_position_tolerance_cm<=500 &&
        c->waypoint_velocity_tolerance_x10>=1 && c->waypoint_velocity_tolerance_x10<=20 &&
        c->braking_accel_min_x10<=c->braking_accel_max_x10 &&
        c->align_collective_full_deg<c->align_collective_start_deg &&
        (!c->max_vert_slew_velocity_x10 || c->min_vert_slew_velocity_x_10<=c->max_vert_slew_velocity_x10);
}
static inline gpsHoldConfig_t gpsHoldDefaults(void) {
    return (gpsHoldConfig_t){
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
        .slew_tracking_tolerance_pct=30,
        .radial_kp_x100=100,
        .radial_ki_x100=20,
        .radial_kd_x100=200,
        .axial_kp_x100=400,
        .axial_ki_x100=30,
        .axial_kd_x100=150,
        .braking_accel_max_x10=100,
        .braking_accel_min_x10=20,
        .slew_horz_accel_x10=20,
        .braking_time_ms=1000,
        .brake_exit_velocity_x_10=6,
        .settle_ms=300,
        .max_angular_rate_x10=3000,
        .max_angular_accel_x10=5000,
        .max_horz_slew_velocity_x10=70,
        .max_vert_slew_velocity_x10=50,
        .min_vert_slew_velocity_x_10=3,
        .hover_pitch_x_10=50,
        .align_collective_start_deg=45,
        .align_collective_full_deg=15,
        .engage_ms=200,
        .collective_deadband_x_10=30,
        .cyclic_deadband_pct=2,
        .braking_jerk_x10=500,
        .integral_accel_max_x10=30,
        .tilt_low_deg=45,
        .tilt_low_speed_x10=70,
        .tilt_high_speed_x10=130,
        .airflow_comp_pct=100,
        .rotor_radius_mm=250,
        .slew_horz_decel_x10=20,
        .slew_horz_accel_time_x10=30,
        .slew_horz_decel_time_x10=10,
        .slew_horz_accel_jerk_x10=25,
        .slew_horz_decel_jerk_x10=25,
        .accel_ff_pct=100,
        .slew_vert_accel_x10=30,
        .slew_vert_decel_x10=50,
        .slew_vert_accel_time_x10=10,
        .slew_vert_decel_time_x10=5,
        .slew_vert_accel_jerk_x10=50,
        .slew_vert_decel_jerk_x10=100,
        .override_pct=5,
        .waypoint_aux_channel=0,
        .waypoint_aux_min_us=1700,
        .waypoint_aux_max_us=2100,
        .waypoint_forward_x10=0,
        .waypoint_right_x10=0,
        .waypoint_up_x10=0,
        .waypoint_velocity_x10=10,
        .waypoint_position_tolerance_cm=50,
        .waypoint_velocity_tolerance_x10=3,
        .drag_x_pct=26,.drag_y_pct=43,.drag_z_pct=21,
        .waypoint_arm_min_us=1300,.waypoint_arm_max_us=1699,
        .waypoint_bench_test=0,
        .waypoint_auto_yaw=0,.waypoint_yaw_p_x100=200,.waypoint_yaw_max_rate=120,.waypoint_heading_tolerance=5,
        .min_brake_speed_x10=30,.max_entry_angle_deg=45,.thrust_trim_gain_pct=100,
    };
}


