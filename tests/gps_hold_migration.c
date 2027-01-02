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
    assert(c.drag_x_pct==26 && c.max_angular_accel_x10==5000 && c.min_brake_speed_x10==30 && c.max_entry_angle_deg==45 && c.thrust_trim_gain_pct==100);
    assert(c.drag_x_pct==26 && c.drag_y_pct==43 && c.drag_z_pct==21);
    c.drag_x_pct=101;assert(!gpsHoldConfigValid(&c,13));c.drag_x_pct=26;
    c.max_entry_angle_deg=81;assert(!gpsHoldConfigValid(&c,13));c.max_entry_angle_deg=45;
    c.min_brake_speed_x10=9;assert(!gpsHoldConfigValid(&c,13));c.min_brake_speed_x10=30;
    c.thrust_trim_gain_pct=301;assert(!gpsHoldConfigValid(&c,13));c.thrust_trim_gain_pct=100;
    gpsHoldConfig_t migrated=gpsHoldDefaults();c.radial_ki_x100=60;memcpy(&migrated,&c,128);
    assert(migrated.radial_ki_x100==60 && migrated.drag_x_pct==26 && migrated.drag_y_pct==43 && migrated.drag_z_pct==21);c.radial_ki_x100=20;
    assert(c.radial_ki_x100==20 && c.braking_jerk_x10==500 && c.axial_kp_x100==400 && c.integral_accel_max_x10==30);
    assert(c.axial_kd_x100==150);
    assert(c.override_pct==5 && c.waypoint_aux_channel==0);
    assert(c.waypoint_arm_min_us==1300 && c.waypoint_arm_max_us==1699 && c.waypoint_bench_test==0);
    c.waypoint_bench_test=1;assert(gpsHoldConfigValid(&c,13));
    c.waypoint_bench_test=2;assert(!gpsHoldConfigValid(&c,13));c.waypoint_bench_test=0;
    migrated=gpsHoldDefaults();memcpy(&migrated,&c,140);assert(migrated.waypoint_bench_test==0);
    migrated=gpsHoldDefaults(); c.waypoint_aux_channel=7;c.waypoint_forward_x10=123;
    memcpy(&migrated,&c,136);
    assert(migrated.waypoint_aux_channel==7 && migrated.waypoint_forward_x10==123 && migrated.waypoint_arm_min_us==1300);
    assert(c.waypoint_auto_yaw==0 && c.waypoint_yaw_p_x100==200 && c.waypoint_yaw_max_rate==120 && c.waypoint_heading_tolerance==5);
    c.waypoint_auto_yaw=1;assert(gpsHoldConfigValid(&c,13));c.waypoint_auto_yaw=2;assert(!gpsHoldConfigValid(&c,13));c.waypoint_auto_yaw=0;
    c.waypoint_yaw_p_x100=0;assert(!gpsHoldConfigValid(&c,13));c.waypoint_yaw_p_x100=200;
    c.waypoint_yaw_max_rate=501;assert(!gpsHoldConfigValid(&c,13));c.waypoint_yaw_max_rate=120;
    c.waypoint_heading_tolerance=0;assert(!gpsHoldConfigValid(&c,13));c.waypoint_heading_tolerance=5;
    migrated=gpsHoldDefaults();memcpy(&migrated,&c,144);
    assert(migrated.waypoint_auto_yaw==0 && migrated.waypoint_yaw_p_x100==200 && migrated.waypoint_yaw_max_rate==120 && migrated.waypoint_heading_tolerance==5);
    // A saved v0.17/v0.18 image keeps its tuning and gains the new defaults.
    c.drag_x_pct=14;c.max_angular_accel_x10=15000;migrated=gpsHoldDefaults();memcpy(&migrated,&c,152);
    assert(migrated.drag_x_pct==14 && migrated.max_angular_accel_x10==15000 && migrated.min_brake_speed_x10==30 && migrated.max_entry_angle_deg==45 && migrated.thrust_trim_gain_pct==100);
    c.drag_x_pct=26;c.max_angular_accel_x10=5000;
    c.waypoint_arm_max_us=1700;assert(!gpsHoldConfigValid(&c,13));
    c.waypoint_arm_max_us=1699;c.waypoint_aux_channel=0;c.waypoint_forward_x10=0;
    float sticks[4]={0};
    for(unsigned axis=0;axis<4;axis++){
        sticks[axis]=.94f;assert(!gpsHoldOverrideTriggered(&c,sticks));
        sticks[axis]=.96f;assert(gpsHoldOverrideTriggered(&c,sticks));
        sticks[axis]=-.96f;assert(gpsHoldOverrideTriggered(&c,sticks));
        sticks[axis]=0;
    }
    c.override_pct=0;sticks[0]=1;assert(!gpsHoldOverrideTriggered(&c,sticks));c.override_pct=5;

    // AUX assignment alone governs the GPS pre-arm requirement.
    for(unsigned active=0;active<=1;active++) for(unsigned vertical=0;vertical<=1;vertical++) {
        c.active=active;c.vertical_only=vertical;
        c.aux_channel=0;assert(!gpsHoldArmingBlocked(&c,false));
        c.aux_channel=7;assert(gpsHoldArmingBlocked(&c,false));
        assert(!gpsHoldArmingBlocked(&c,true));
    }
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
    assert(c.slew_horz_accel_x10==10 && c.braking_jerk_x10==655350 && c.hover_pitch_x_10==55);
    assert(c.slew_horz_decel_x10==20 && c.slew_horz_accel_time_x10==30 && c.accel_ff_pct==100);
    assert(gpsHoldMigrateV2(&c,&v6,offsetof(gpsHoldV2Config_t,jerk),13));
    assert(c.braking_jerk_x10==500 && c.rotor_radius_mm==250);
    assert(gpsHoldMigrateV2(&c,&v6,offsetof(gpsHoldV2Config_t,d_filter_ms),13));
    assert(c.braking_jerk_x10==655350 && c.integral_accel_max_x10==30);
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.active==1 && c.aux_channel==7 && c.declination_deg==-7 && c.hover_pitch_x_10==55);
    assert(c.braking_accel_max_x10==100 && c.braking_accel_min_x10==20 && c.slew_horz_accel_x10==30 && c.brake_exit_velocity_x_10==6);
    assert(c.max_horz_slew_velocity_x10==65 && c.max_vert_slew_velocity_x10==50 && c.min_vert_slew_velocity_x_10==3);
    assert(c.radial_ki_x100==20 && c.braking_jerk_x10==500);
    assert(c.axial_kp_x100==400 && c.collective_deadband_x_10==30);
    h.old_brake_exit_speed=45;h.old_braking_accel_max=10000;
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.brake_exit_velocity_x_10==5 && c.braking_accel_max_x10==1000);
    assert(!gpsHoldMigrateV03(&c,&h,sizeof h-1,&v,sizeof v,13));
    h.aux=14;assert(!gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    gpsHoldV3Config_t v8={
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
        .braking_accel_max_x10=100,
        .braking_accel_min_x10=20,
        .slew_accel_x10=20,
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
        .braking_jerk_x10=500,
        .d_filter_ms=50,
        .tilt_low_deg=45,
        .tilt_low_speed=7,
        .tilt_high_speed=13,
        .airflow_comp_pct=100,
        .rotor_radius_mm=250,
        .slew_decel_x10=20,
        .slew_accel_time_x10=30,
        .slew_decel_time_x10=10,
        .slew_accel_jerk_x10=25,
        .slew_decel_jerk_x10=25,
        .accel_ff_pct=100,
    };
    assert(sizeof(v8)==92);
    v8.active=1;v8.aux_channel=7;v8.slew_decel_x10=50;v8.slew_accel_time_x10=10;
    v8.tilt_high_speed=65535;v8.max_angular_accel=5000;
    assert(gpsHoldMigrateV3(&c,&v8,sizeof(v8),13));
    assert(c.active==1 && c.aux_channel==7 && c.slew_horz_decel_x10==50 && c.slew_horz_accel_time_x10==10);
    assert(c.slew_vert_accel_x10==30 && c.slew_vert_decel_x10==50 && c.slew_vert_decel_time_x10==5);
    assert(c.tilt_high_speed_x10==655350U && c.max_angular_accel_x10==50000);
    assert(c.max_horz_slew_velocity_x10==70 && c.max_vert_slew_velocity_x10==50);
    gpsHoldV4Config_t v9;
    memcpy(&v9,&c,sizeof(v9));
    v9.active=1;v9.aux_channel=7;v9.vel_kp=999;v9.vel_z_kd=42;v9.d_filter_ms=120;
    v9.slew_vert_decel_x10=45;v9.declination_deg=-7;
    assert(gpsHoldMigrateV4(&c,&v9,sizeof v9,13));
    assert(c.active==1 && c.aux_channel==7 && c.declination_deg==-7 && c.slew_vert_decel_x10==45);
    assert(c.axial_kp_x100==400 && c.axial_kd_x100==150 && c.radial_kp_x100==100 && c.integral_accel_max_x10==30 && c.slew_tracking_tolerance_pct==30);
    printf("GPS Hold migration passed (v0.3 PG sizes: %zu, %zu; v0.9: %zu)\n",sizeof h,sizeof v,sizeof c);
}
