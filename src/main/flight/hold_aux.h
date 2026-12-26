#pragma once
#include <stdint.h>
#include <stdbool.h>
typedef enum { HOLD_AUX_INVALID, HOLD_AUX_OFF, HOLD_AUX_ON } holdAuxState_e;
static inline holdAuxState_e holdAuxState(unsigned aux,unsigned minUs,unsigned maxUs,
    unsigned controlCount,unsigned maxAux,unsigned channelCount,const float *input,bool rxOK)
{
    if (!rxOK || !aux || aux>maxAux || minUs<900 || maxUs>2100 || minUs>maxUs ||
        controlCount+aux>channelCount) return HOLD_AUX_INVALID;
    union { float f; uint32_t u; } raw={.f=input[controlCount+aux-1]};
    if ((raw.u&0x7f800000U)==0x7f800000U) return HOLD_AUX_INVALID;
    return raw.f>=minUs && raw.f<=maxUs ? HOLD_AUX_ON : HOLD_AUX_OFF;
}
