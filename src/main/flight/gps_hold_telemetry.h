// GPS Hold v0.12a GPST wire format. Positive, signed-16-compatible.
#pragma once
#include <stdint.h>
// 0..2 hold mode, 3 inside deadband, 4..9 Box status, 10 waypoint target dirty, 14 format marker.
static inline int16_t gpsHoldPackTelemetry(int16_t hold, uint8_t box)
{
    const unsigned mode = hold < 0 ? -(int32_t)hold : hold;
    return (int16_t)(0x4000u | (mode <= 6 ? mode : 0u) |
        (hold > 0 && mode <= 6 ? 8u : 0u) | ((unsigned)(box & 63u) << 4));
}
