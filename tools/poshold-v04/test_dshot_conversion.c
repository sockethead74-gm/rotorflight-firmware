/* GPL-3.0-or-later. Test exact extracted production mapping with real header constants.
 * Full DShot driver/STM32 DMA support is compiled by the separate target build.
 */
#include <assert.h>
#include <stdio.h>
#include "platform.h"
#include "common/maths.h"
#include "drivers/motor.h"
#include "drivers/dshot_command.h"
#include "drivers/dshot.h"
#include "pg/motor.h"
#include "dshot_conversion_under_test.inc"

#include "drivers/timer.h"
ioTag_t timerioTagGetByUsage(timerUsageFlag_e usageFlag, uint8_t index) { (void)usageFlag; (void)index; return 0; }

int main(void)
{
    extern void pgResetFn_motorConfig(motorConfig_t *);
    pgResetFn_motorConfig(&motorConfig_System);
    assert(motorConfig()->dshotThrottleDeadband==0);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,0.0f)==DSHOT_CMD_MOTOR_STOP);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,1.0f)==DSHOT_MAX_THROTTLE);
    uint16_t tail=dshotConvertToInternal(1,MOTOR_CONTROL_UNIDIR,.04f);
    uint16_t forward=dshotConvertToInternal(0,MOTOR_CONTROL_BIDIR,.04f);
    uint16_t reverse=dshotConvertToInternal(0,MOTOR_CONTROL_BIDIR,-.04f);
    motorConfig_System.dshotThrottleDeadband=70;
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,.04f)==DSHOT_CMD_MOTOR_STOP);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,.07f)==DSHOT_CMD_MOTOR_STOP);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,.071f)>=DSHOT_MIN_THROTTLE);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,1.0f)==DSHOT_MAX_THROTTLE);
    assert(dshotConvertToInternal(1,MOTOR_CONTROL_UNIDIR,.04f)==tail);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_BIDIR,.04f)==forward);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_BIDIR,-.04f)==reverse);
    motorConfig_System.dshotThrottleDeadband=255;
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,.2f)==DSHOT_CMD_MOTOR_STOP);
    assert(dshotConvertToInternal(0,MOTOR_CONTROL_UNIDIR,.201f)>=DSHOT_MIN_THROTTLE);
    puts("PASS DShot mapping: default, cutoff, maximum, tail/reversible isolation and clamp.");
    return 0;
}
