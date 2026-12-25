/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#include "platform.h"
#if defined(USE_POSHOLD_SHADOW) && defined(USE_IMU_SHADOW) && defined(USE_ACC) && defined(USE_MAG) && defined(USE_GPS)
#include "pg/pg_ids.h"
#include "pg/poshold_shadow.h"
PG_REGISTER_WITH_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig, PG_POSHOLD_SHADOW_CONFIG, 0);
PG_RESET_TEMPLATE(posholdShadowConfig_t, posholdShadowConfig,
    .enabled = 1,
    .gps_delay_ms = 200,
    .gps_velocity_noise_cms = 5,
    .declination_cdeg = 0,
    .position_p = 30,
    .position_i = 30,
    .position_d = 30,
    .position_a = 30,
    .max_angle = 25,
    .bench_enable = 0,
    .flight_enable = 0
);
#endif
