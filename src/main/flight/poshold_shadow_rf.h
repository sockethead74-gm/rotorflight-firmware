/* GPL-3.0-or-later. Cooperative diagnostic API only. */
#pragma once
#include "flight/poshold_fusion.h"
#ifdef POSHOLD_SHADOW_ENABLED
// Explicit bench configuration. No automatic heading certification.
// Changing config resets history and requires a healthy switch OFF then ON.
void posholdShadowInit(void);
bool posholdShadowConfigure(const ps_config_t *config);
void posholdShadowCapture(timeUs_t now);
void posholdShadowUpdate(timeUs_t now);
bool posholdShadowGetDiagnostics(timeUs_t now,ps_diag_t *out);

// Existing eight signed Blackbox debug channels; status is packed in field 4.
// Angle targets are absolute RF attitude degrees in centidegrees.
enum {
    PS_LOG_SWITCH=1U<<0, PS_LOG_RX_OK=1U<<1, PS_LOG_CONFLICT=1U<<2,
    PS_LOG_READY=1U<<3, PS_LOG_REQUEST=1U<<4, PS_LOG_ESTIMATE_VALID=1U<<5,
    PS_LOG_CORRECTION_VALID=1U<<6, PS_LOG_PILOT_ANGLE_VALID=1U<<7,
    PS_LOG_LARGE_STICK=1U<<8, PS_LOG_ARMED=1U<<9, PS_LOG_NEED_OFF=1U<<10,
    PS_LOG_ANGLE_MODE=1U<<11
};
#define PS_LOG_STATUS_SHIFT 16
void posholdShadowReadLog(timeUs_t now,int32_t values[8]);
#endif
