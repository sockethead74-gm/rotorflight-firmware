#include <assert.h>
#include <stdio.h>
#include "pg/gps_hold_migration.h"
int main(void) {
    gpsHoldV03Config_t h={.gps_delay_ms=200,.declination_deg=-7,.slew_deadband=2,.aux=7,.aux_min_us=1700,.aux_max_us=2100,
        .old_active=1,.old_upright_only=1,.old_pos_kp=100,.old_vel_kp=200,.old_vel_ki=10,.old_vel_kd=26,.old_vel_z_kp=588,.old_vel_z_ki=196,
        .old_slew_accel=300,.old_braking_accel_max=1000,.old_braking_accel_min=200,.old_braking_time_ms=1000,
        .old_max_angular_rate=300,.old_max_angular_accel=1500,.old_align_collective_start_deg=45,.old_align_collective_full_deg=15,
        .old_min_rpm=1000,.old_brake_exit_speed=30,.old_settle_ms=300,.old_engage_ms=200,.old_hover_pitch=55,.slew_max_speed_x10=65};
    gpsHoldV03Vertical_t v={.move_speed_x10=50,.min_move_speed=3,.deadband=30};
    gpsHoldConfig_t c=gpsHoldDefaults();
    assert(gpsHoldConfigValid(&c,13));
    assert(c.vel_ki==60 && c.braking_jerk_x10==500 && c.vel_z_kp==150 && c.d_filter_ms==50);
    gpsHoldV2Config_t v6={0};
    // Populate old layout from its defaults, then exercise both normal and max jerk.
    v6=(gpsHoldV2Config_t){.active=1,.upright_only=1,.aux_channel=7,.aux_min_us=1700,.aux_max_us=2100,
        .min_rpm=1000,.sensor_delay_ms=200,.declination_deg=-7,.pos_kp=100,.vel_kp=200,.vel_ki=60,.vel_kd=26,
        .vel_z_kp=150,.vel_z_ki=196,.braking_accel_max=10,.braking_accel_min=2,.slew_accel=1,.braking_time_ms=1000,
        .brake_exit_velocity_x_10=6,.settle_ms=300,.max_angular_rate=300,.max_angular_accel=1500,
        .max_horz_slew_velocity=7,.max_vert_slew_velocity=5,.min_vert_slew_velocity_x_10=3,.hover_pitch_x_10=55,
        .align_collective_start_deg=45,.align_collective_full_deg=15,.engage_ms=200,.collective_deadband_x_10=30,
        .cyclic_deadband_pct=2,.jerk=65535,.d_filter_ms=50,.tilt_low_deg=45,.tilt_low_speed=7,.tilt_high_speed=13,
        .airflow_comp_pct=100,.rotor_radius_mm=300};
    assert(gpsHoldMigrateV2(&c,&v6,sizeof(v6),13));
    assert(c.slew_accel_x10==10 && c.braking_jerk_x10==655350 && c.hover_pitch_x_10==55);
    assert(c.slew_decel_x10==20 && c.slew_accel_time_x10==30 && c.accel_ff_pct==100);
    assert(gpsHoldMigrateV2(&c,&v6,offsetof(gpsHoldV2Config_t,jerk),13));
    assert(c.braking_jerk_x10==500 && c.rotor_radius_mm==250);
    assert(gpsHoldMigrateV2(&c,&v6,offsetof(gpsHoldV2Config_t,d_filter_ms),13));
    assert(c.braking_jerk_x10==655350 && c.d_filter_ms==50);
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.active==1 && c.aux_channel==7 && c.declination_deg==-7 && c.hover_pitch_x_10==55);
    assert(c.braking_accel_max_x10==100 && c.braking_accel_min_x10==20 && c.slew_accel_x10==30 && c.brake_exit_velocity_x_10==6);
    assert(c.max_horz_slew_velocity==7 && c.max_vert_slew_velocity==5 && c.min_vert_slew_velocity_x_10==3);
    assert(c.vel_ki==10 && c.braking_jerk_x10==500);
    assert(c.vel_z_kp==588 && c.collective_deadband_x_10==30);
    h.old_brake_exit_speed=45;h.old_braking_accel_max=10000;
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.brake_exit_velocity_x_10==5 && c.braking_accel_max_x10==1000);
    assert(!gpsHoldMigrateV03(&c,&h,sizeof h-1,&v,sizeof v,13));
    h.aux=14;assert(!gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    printf("GPS Hold migration passed (v0.3 PG sizes: %zu, %zu; v0.7: %zu)\n",sizeof h,sizeof v,sizeof c);
}
