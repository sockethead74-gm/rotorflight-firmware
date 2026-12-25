/* GPL-3.0-or-later. Test actual governor compatibility guard. */
#include <assert.h>
#include <stdio.h>
#ifndef CLEAR_BIT
#define CLEAR_BIT(REG, BITMASK) ((REG) &= ~(BITMASK))
#endif
#include "flight/governor.c"
int main(void)
{
    gov.govMode=GOV_MODE_NONE;
    assert(governorCanArmAtThrottleHold(.03f));
    gov.govMode=GOV_MODE_DIRECT; gov.state=GOV_STATE_THROTTLE_OFF;
    gov.throttleType=GOV_THROTTLE_NORMAL; gov.idleThrottle=.02f; gov.handoverThrottle=.1f;
    assert(governorCanArmAtThrottleHold(.03f));
    gov.govMode=GOV_MODE_ELECTRIC; gov.throttleType=GOV_THROTTLE_SWITCH;
    assert(governorCanArmAtThrottleHold(.03f));
    gov.state=GOV_STATE_ACTIVE; assert(!governorCanArmAtThrottleHold(.03f)); gov.state=GOV_STATE_THROTTLE_OFF;
    gov.throttleType=GOV_THROTTLE_FUNCTION; assert(!governorCanArmAtThrottleHold(.03f)); gov.throttleType=GOV_THROTTLE_SWITCH;
    gov.idleThrottle=.031f; assert(!governorCanArmAtThrottleHold(.03f)); gov.idleThrottle=.02f;
    gov.handoverThrottle=.03f; assert(!governorCanArmAtThrottleHold(.03f)); gov.handoverThrottle=.1f;
    gov.govMode=GOV_MODE_LIMIT; assert(!governorCanArmAtThrottleHold(.03f));
    puts("PASS actual governor guard: mode, state, throttle type, idle and handover checks.");
    return 0;
}
