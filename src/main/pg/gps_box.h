// GPL-3.0-or-later. Separate PG: preserve existing GPS Hold tuning.
#pragma once
#include "pg/pg.h"
#include "flight/box_mode.h"
typedef struct { boxDimensions_t dims; uint8_t aux_channel; uint16_t aux_min_us,aux_max_us; } gpsBoxConfig_t;
PG_DECLARE(gpsBoxConfig_t,gpsBoxConfig);
