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

#pragma once

#include <stdint.h>
#include <stdbool.h>

enum {
    ALT_SOURCE_DEFAULT = 0,
    ALT_SOURCE_BARO_ONLY,
    ALT_SOURCE_GPS_ONLY,
};

typedef struct positionConfig_s {
    uint8_t alt_source;
    uint8_t baro_alt_lpf;
    uint8_t baro_offset_lpf;
    uint8_t gps_alt_lpf;
    uint8_t gps_offset_lpf;
    uint8_t gps_min_sats;
    uint8_t vario_lpf;
} positionConfig_t;

PG_DECLARE(positionConfig_t, positionConfig);


// Separate experimental PG; stock position settings and layout stay unchanged.
typedef struct verticalHoldConfig_s {
    uint16_t engage_ms;    // entry blend duration in milliseconds
    uint16_t hover_pitch; // nominal upright hover feedforward, tenths of a degree
    uint16_t min_rpm;     // user-verified minimum operating headspeed; 0 disables
    uint16_t kp, ki, kd;  // hundredths of physical-unit gains
    uint16_t altitude_kp; // hundredths of 1/s
    uint16_t max_v;       // cm/s
    uint8_t aux;          // 1-indexed AUX channel, 0 disables
    uint8_t max_tilt_deg; // upright inclination limit
    uint16_t aux_min_us, aux_max_us;
    int16_t min_pitch;    // tenths of a degree, signed
    uint16_t deadband;    // tenths of a degree either side of captured neutral
    uint16_t legacy_move_speed; // cm/s, retained for older EEPROM layouts
    uint8_t tilt_comp;    // percent
    uint8_t reserved_v02_padding; // old PG ended at offset 30
    uint8_t min_move_speed; // tenths of m/s; append after legacy padding
    uint16_t move_speed_x10; // tenths of m/s, symmetric
} verticalHoldConfig_t;

PG_DECLARE(verticalHoldConfig_t, verticalHoldConfig);

