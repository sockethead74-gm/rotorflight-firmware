/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>

#include "platform.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"
#include "pg/position.h"

PG_REGISTER_WITH_RESET_TEMPLATE(positionConfig_t, positionConfig, PG_POSITION, 0);

PG_RESET_TEMPLATE(positionConfig_t, positionConfig,
    .alt_source = ALT_SOURCE_DEFAULT,
    .baro_alt_lpf = 100,
    .baro_offset_lpf = 5,
    .gps_alt_lpf = 25,
    .gps_offset_lpf = 5,
    .gps_min_sats = 12,
    .vario_lpf = 50,
);

PG_REGISTER_WITH_RESET_TEMPLATE(verticalHoldConfig_t, verticalHoldConfig, PG_VERTICAL_HOLD, 0);
PG_RESET_TEMPLATE(verticalHoldConfig_t, verticalHoldConfig,
    .hover_pitch = 50,
    .engage_ms = 200,
    .min_rpm = 1300,
    .kp = 300,
    .ki = 100,
    .kd = 0,
    .altitude_kp = 100,
    .max_v = 50,
    .aux = 0,
    .aux_min_us = 1700, .aux_max_us = 2100,
    .max_tilt_deg = 60,
    .min_pitch = -30,
    .deadband = 30,
    .legacy_move_speed = 500,
    .move_speed_x10 = 50,
    .min_move_speed = 3,
    .tilt_comp = 50,
);

