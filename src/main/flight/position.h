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

void positionInit(void);
void positionUpdate(void);
void verticalHoldRefreshConfig(void);

float getAltitude(void);
float getVario(void);

int getEstimatedAltitudeCm(void);
int getEstimatedVarioCms(void);

// Collective setpoint units, returns manual unchanged when hold is inactive.
float verticalHoldApply(float manual);


#include <stdint.h>
enum { VH_LOG_Z,VH_LOG_V,VH_LOG_TARGET_Z,VH_LOG_TARGET_V,VH_LOG_MANUAL,VH_LOG_COMMAND,VH_LOG_APPLIED,VH_LOG_NEUTRAL,VH_LOG_CAPTURE,VH_LOG_STATUS,VH_LOG_COUNT };
void verticalHoldReadLog(int32_t values[VH_LOG_COUNT]);
