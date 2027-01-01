// GPS Hold v0.18 GPST wire format. Signed 16-bit, no legacy marker.
#pragma once
#include <stdint.h>
// 0..3 controller mode, 4..6 Box state, 7 data dirty, 8 home valid,
// 9 MSP permission, 10..14 reserved, 15 outside collective deadband.
static inline int16_t gpsHoldPackTelemetry(int16_t hold,uint8_t box)
{
    unsigned mode=hold<0?-(int32_t)hold:hold;
    if(mode>8) mode=0;
    const uint16_t b=(uint16_t)(box&63u);
    const uint16_t word=(uint16_t)(mode|(b<<4)|((mode&&hold<0)?0x8000u:0u));
    return (int16_t)((word&0x8000u)?(int32_t)word-65536:(int32_t)word);
}
