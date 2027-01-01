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

#define MSP2_GET_SMARTFUEL_CONFIG           0x4000
#define MSP2_SET_SMARTFUEL_CONFIG           0x4001

// IDs 0x4F00-09 retired (legacy hold protocol); never reuse.
#define MSP2_GET_GPS_HOLD_CONFIG    0x4F0A
#define MSP2_COMMIT_GPS_HOLD_CONFIG 0x4F0B

#define MSP2_GET_GPS_BOX_CONFIG 0x4F0C
#define MSP2_ACK_GPS_BOX_CONFIG 0x4F0D
#define MSP2_GET_GPS_BOX_HOME 0x4F0E
#define MSP2_GET_GPS_WAYPOINT 0x4F0F
#define MSP2_ACK_GPS_WAYPOINT 0x4F10
