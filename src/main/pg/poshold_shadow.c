/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#include "platform.h"
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#include "pg/pg_ids.h"
#include "pg/poshold_shadow.h"
PG_REGISTER_WITH_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig, PG_POSHOLD_SHADOW_CONFIG, 1);
PG_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig,
    .gps_delay_ms = 200,
    .gps_velocity_noise_cms = 5,
    .declination_deg = 0,
    .position_p = 30,
    .position_i = 30,
    .position_d = 10,
    .position_a = 10,
    .max_angle = 25,
    .bench_enable = 0,
    .brake_max_angle = 45,
    .brake_exit_speed = 20,
    .slew_max_speed = 650,
    .slew_deadband = 2,
    .aux = 0, .aux_min_us = 1700, .aux_max_us = 2100
);
#endif

