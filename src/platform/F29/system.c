/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

#include "common/time.h"
#include "common/utils.h"

#include "drivers/light_led.h"
#include "drivers/persistent.h"
#include "drivers/sound_beeper.h"
#include "drivers/system.h"
#include "drivers/time.h"

#include "av32_link.h"

#include "inc/hw_ipc.h"
#include "sysctl.h"

#define RESET_REQUEST_TIMEOUT_MS 100

uint32_t SystemCoreClock;

// The device puts its identity into RAM that belongs to CPU1, so it stays 0 here
uint32_t systemUniqueId[3];

static uint32_t usTicks;
static float usTicksInv;

// 2^32 ticks are wrapUs microseconds and wrapTicks ticks
static uint32_t wrapUs;
static uint32_t wrapTicks;

void cycleCounterInit(void)
{
    usTicks = SystemCoreClock / 1000000;
    usTicksInv = 1e6f / SystemCoreClock;
    wrapUs = (1ULL << 32) / usTicks;
    wrapTicks = (1ULL << 32) % usTicks;
}

void systemInit(void)
{
    // CPU1 sets the PLL. CPU3 reads the settings and must know the crystal.
    SystemCoreClock = SysCtl_getClock(SYSTEM_HSE_MHZ * 1000000);
    cycleCounterInit();

    persistentObjectInit();
    f29InterruptInit();
    __enable_irq();
}

void f29EnablePeripheralClock(uint32_t peripheral)
{
    SysCtl_enablePeripheral((SysCtl_PeripheralPCLOCKCR)peripheral);
    for (int i = 0; i < 10; i++) {      // TRM SPRUJ79C 2.6.3.3
        NOP;
    }
}

void systemReset(void)
{
    // CPU1 also uses the pins and clocks, so let it stop the motors and do the reset
    if (av32LinkIsInitialised()) {
        av32LinkRequest(AV32_IF_REQ_RESTART_FC);
        av32_if_cmd_t stop = { .imu_temp_0c1 = AV32_IF_NO_TEMP };
        for (int i = 0; i < RESET_REQUEST_TIMEOUT_MS; i++) {
            av32LinkSend(&stop, getCycleCounter());
            delay(1);
        }
    }

    f29ResetCpu();
}

// CPU1 selects the boot mode, so this is a normal reset
void systemResetToBootloader(bootloaderRequestType_e requestType)
{
    UNUSED(requestType);
    systemReset();
}

// Low word of the 64-bit counter that all CPUs share. It runs at SYSCLK (TRM
// SPRUJ79C 15.4).
FAST_CODE uint32_t getCycleCounter(void)
{
    return HWREG(IPCCOUNTER_BASE + IPC_O_COUNTERL);
}

// A read of the low word stores the high word for the next read. An interrupt or
// another CPU can replace the stored value, but that only matters if the low word
// wrapped in between.
FAST_CODE static uint64_t getCycleCounter64(void)
{
    uint32_t low;
    uint32_t high;
    do {
        low = HWREG(IPCCOUNTER_BASE + IPC_O_COUNTERL);
        high = HWREG(IPCCOUNTER_BASE + IPC_O_COUNTERH);
    } while (HWREG(IPCCOUNTER_BASE + IPC_O_COUNTERL) < low);

    return ((uint64_t)high << 32) | low;
}

// The compiler calls a library function for each division, and Betaflight calls
// micros() many times in a loop. wrapUs is also the reciprocal of usTicks, scaled
// by 2^32 and rounded down, so the estimate is exact or one too low.
FAST_CODE static uint32_t ticksToUs(uint32_t ticks, uint32_t *remainder)
{
    uint32_t us = ((uint64_t)ticks * wrapUs) >> 32;
    *remainder = ticks - us * usTicks;
    if (*remainder >= usTicks) {
        *remainder -= usTicks;
        us++;
    }
    return us;
}

FAST_CODE timeUs_t micros(void)
{
    const uint64_t ticks = getCycleCounter64();
    const uint32_t wraps = ticks >> 32;

    uint32_t remainderLow;
    uint32_t remainderWraps;
    const uint32_t us = wraps * wrapUs + ticksToUs(ticks, &remainderLow) + ticksToUs(wraps * wrapTicks, &remainderWraps);

    return remainderLow + remainderWraps >= usTicks ? us + 1 : us;
}

FAST_CODE timeUs_t microsISR(void)
{
    return micros();
}

timeMs_t millis(void)
{
    return getCycleCounter64() / (usTicks * 1000);
}

void delayMicroseconds(uint32_t us)
{
    const timeUs_t start = micros();
    while (micros() - start < us) {
    }
}

void delay(uint32_t ms)
{
    while (ms--) {
        delayMicroseconds(1000);
    }
}

FAST_CODE int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles / (int32_t)usTicks;
}

FAST_CODE float clockCyclesToMicrosf(int32_t clockCycles)
{
    return clockCycles * usTicksInv;
}

FAST_CODE int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return 10 * clockCycles / (int32_t)usTicks;
}

FAST_CODE int32_t clockCyclesTo100thMicros(int32_t clockCycles)
{
    return 100 * clockCycles / (int32_t)usTicks;
}

FAST_CODE uint32_t clockMicrosToCycles(uint32_t us)
{
    return us * usTicks;
}

static void indicate(uint8_t count, uint16_t duration)
{
    LED1_ON;
    LED0_OFF;

    while (count--) {
        LED1_TOGGLE;
        LED0_TOGGLE;
        BEEP_ON;
        delay(duration);

        LED1_TOGGLE;
        LED0_TOGGLE;
        BEEP_OFF;
        delay(duration);
    }
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    while (repeatCount--) {
        indicate(WARNING_FLASH_COUNT, WARNING_FLASH_DURATION_MS);
        delay(WARNING_PAUSE_DURATION_MS);
        indicate(mode + 1, WARNING_CODE_DURATION_LONG_MS);
        delay(1000);
    }
}

void failureMode(failureMode_e mode)
{
    indicateFailure(mode, 10);
    systemReset();
}

// CPU1 owns the pin settings
void unusedPinsInit(void)
{
}
