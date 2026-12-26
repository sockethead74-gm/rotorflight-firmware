/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#pragma once
#include "pg/pg.h"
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
    uint16_t brake_exit_speed, slew_max_speed;
    uint8_t aux;
    uint16_t aux_min_us, aux_max_us;
#ifdef USE_3D_HOLD
    uint16_t hold3d_baro_drift_tau_s; // zero disables slow GPS correction
#endif
} posholdShadowConfig_t;
PG_DECLARE(posholdShadowConfig_t, posholdShadowConfig);


