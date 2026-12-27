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
    assert(c.vel_ki==60 && c.jerk==50 && c.vel_z_kp==150 && c.d_filter_ms==50);
    gpsHoldConfig_t v5=c;v5.vel_z_kp=90;v5.d_filter_ms=0;
    memcpy(&c,&v5,offsetof(gpsHoldConfig_t,d_filter_ms));
    assert(c.vel_z_kp==90 && c.d_filter_ms==50 && c.rotor_radius_mm==250);
    // v0.4 PG v2 reset then prefix copy preserves tuning and initializes jerk.
    gpsHoldConfig_t old=c;old.vel_ki=42;old.jerk=0;
    memcpy(&c,&old,offsetof(gpsHoldConfig_t,jerk));
    assert(c.vel_ki==42 && c.jerk==50);
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.active==1 && c.aux_channel==7 && c.declination_deg==-7 && c.hover_pitch_x_10==55);
    assert(c.braking_accel_max==10 && c.braking_accel_min==2 && c.slew_accel==3 && c.brake_exit_velocity_x_10==6);
    assert(c.max_horz_slew_velocity==7 && c.max_vert_slew_velocity==5 && c.min_vert_slew_velocity_x_10==3);
    assert(c.vel_ki==10 && c.jerk==50);
    assert(c.vel_z_kp==588 && c.collective_deadband_x_10==30);
    h.old_brake_exit_speed=45;h.old_braking_accel_max=10000;
    assert(gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    assert(c.brake_exit_velocity_x_10==5 && c.braking_accel_max==100);
    assert(!gpsHoldMigrateV03(&c,&h,sizeof h-1,&v,sizeof v,13));
    h.aux=14;assert(!gpsHoldMigrateV03(&c,&h,sizeof h,&v,sizeof v,13));
    printf("GPS Hold migration passed (v0.3 PG sizes: %zu, %zu; v0.6: %zu)\n",sizeof h,sizeof v,sizeof c);
}
