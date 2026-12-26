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

#define MSP2_GET_HORIZ_HOLD               0x4F00
#define MSP2_SET_HORIZ_HOLD               0x4F01 // reserved UP1, rejected in UP2
#define MSP2_GET_VERT_HOLD                0x4F02
#define MSP2_SET_VERT_HOLD                0x4F03 // reserved UP1, rejected in UP2
#define MSP2_GET_THROTTLE_CONFIG          0x4F04
#define MSP2_SET_THROTTLE_CONFIG          0x4F05 // reserved UP1, rejected in UP2
#define MSP2_COMMIT_UNIFIED_CONFIG        0x4F06 // UP2 atomic all-group write and save

#define MSP2_GET_3D_HOLD_CONFIG            0x4F08 // UP3 native settings
#define MSP2_COMMIT_3D_HOLD_CONFIG         0x4F09 // UP3 atomic legacy + native + throttle
