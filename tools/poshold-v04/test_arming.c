/* GPL-3.0-or-later. Exercise actual arming exception with mocked hardware inputs. */
#include <assert.h>
#include <stdio.h>
#include "fc/core.c"

static bool protocolEnabled, rxReceiving, rxValid, failsafe, boxFailsafe, bypass, govAllowed, overridden;
static uint8_t motorCountFixture;
static float throttleInput, rawRpm;
static int outputRpm;
static int16_t motorOutput;
bool isMotorProtocolEnabled(void) { return protocolEnabled; }
uint8_t getMotorCount(void) { return motorCountFixture; }
bool rxIsReceivingSignal(void) { return rxReceiving; }
bool rxAreFlightChannelsValid(void) { return rxValid; }
bool failsafeIsActive(void) { return failsafe; }
bool IS_RC_MODE_ACTIVE(boxId_e box) { return (box==BOXFAILSAFE && boxFailsafe) || (box==BOXGOVBYPASS && bypass); }
float getThrottleInput(void) { return throttleInput; }
bool governorCanArmAtThrottleHold(float threshold) { assert(threshold>0.0f && threshold<=0.1f); return govAllowed; }
bool hasMotorOverride(uint8_t motor) { assert(motor==0); return overridden; }
int16_t getMotorOutput(uint8_t motor) { assert(motor==0); return motorOutput; }
float getMotorRawRPMf(uint8_t motor) { assert(motor==0); return rawRpm; }
int getMotorRPM(uint8_t motor) { assert(motor==0); return outputRpm; }

#include "drivers/timer.h"
ioTag_t timerioTagGetByUsage(timerUsageFlag_e usageFlag, uint8_t index) { (void)usageFlag; (void)index; return 0; }

int main(void)
{
    extern const armingConfig_t pgResetTemplate_armingConfig;
    extern void pgResetFn_motorConfig(motorConfig_t *);
    armingConfig_System=pgResetTemplate_armingConfig;
    pgResetFn_motorConfig(&motorConfig_System);
    assert(armingConfig()->throttle_threshold==0);
    assert(motorConfig()->dshotThrottleDeadband==0);
    assert(!canArmAtThrottleHold());
    armingConfig_System.throttle_threshold=30;
    protocolEnabled=rxReceiving=rxValid=govAllowed=true;
    motorCountFixture=1;
    motorConfig_System.dev.motorControlMode[0]=MOTOR_CONTROL_UNIDIR;
    throttleInput=0.029f;
    assert(canArmAtThrottleHold());
    assert(motorConfig()->dshotThrottleDeadband==0);
    throttleInput=0.031f; assert(!canArmAtThrottleHold()); throttleInput=0.029f;
    protocolEnabled=false; assert(!canArmAtThrottleHold()); protocolEnabled=true;
    motorCountFixture=2; assert(!canArmAtThrottleHold()); motorCountFixture=1;
    motorConfig_System.dev.motorControlMode[0]=MOTOR_CONTROL_BIDIR;
    assert(!canArmAtThrottleHold()); motorConfig_System.dev.motorControlMode[0]=MOTOR_CONTROL_UNIDIR;
    rxReceiving=false; assert(!canArmAtThrottleHold()); rxReceiving=true;
    rxValid=false; assert(!canArmAtThrottleHold()); rxValid=true;
    failsafe=true; assert(!canArmAtThrottleHold()); failsafe=false;
    boxFailsafe=true; assert(!canArmAtThrottleHold()); boxFailsafe=false;
    bypass=true; assert(!canArmAtThrottleHold()); bypass=false;
    govAllowed=false; assert(!canArmAtThrottleHold()); govAllowed=true;
    overridden=true; assert(!canArmAtThrottleHold()); overridden=false;
    motorOutput=1; assert(!canArmAtThrottleHold()); motorOutput=0;
    rawRpm=1.0f; assert(!canArmAtThrottleHold()); rawRpm=0.0f;
    outputRpm=1; assert(!canArmAtThrottleHold()); outputRpm=0;
    assert(canArmAtThrottleHold());
    armingConfig_System.throttle_threshold=255;
    throttleInput=0.11f; assert(!canArmAtThrottleHold());
    puts("PASS actual arming exception: defaults disabled, independent of DShot, threshold and all existing interlocks.");
    return 0;
}
