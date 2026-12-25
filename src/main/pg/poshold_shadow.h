/* GPL-3.0-or-later. Diagnostic-only horizontal fusion settings. */
#pragma once
#include "pg/pg.h"
typedef struct {
    uint8_t enabled;
    uint16_t gps_delay_ms;
    uint16_t gps_velocity_noise_cms;
    int16_t declination_cdeg;
} posholdShadowConfig_t;
PG_DECLARE(posholdShadowConfig_t, posholdShadowConfig);
