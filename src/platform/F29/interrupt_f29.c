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

#include "interrupt.h"
#include "inc/hw_sysctl.h"
#include "watchdog.h"

#define F29_INTERRUPT_COUNT 256

// Resets CPU3 only: a write with wrong check bits makes the watchdog of this CPU
// reset at once (TRM SPRUJ79C, WDCR register and section 2.3.6). The TRM does not say
// if this also holds while the watchdog is disabled, so enable it first. The register
// can lose a write that comes less than 69 cycles after another one.
__attribute__((always_inline, noreturn)) static inline void resetCpu(void)
{
    for (;;) {
        HWREGH(WD_BASE + SYSCTL_O_WDCR) = SYSCTL_WD_CHKBITS;
        for (int i = 0; i < 100; i++) {
            NOP;
        }
        HWREGH(WD_BASE + SYSCTL_O_WDCR) = 0;
        for (int i = 0; i < 100; i++) {
            NOP;
        }
    }
}

__attribute__((noreturn)) void f29ResetCpu(void)
{
    resetCpu();
}

// CPU1 sets the NMI vector of CPU3 to the address of this section. After an NMI
// the state of the CPU is not known, so the only safe step is a reset. The motor
// commands stop at the same time and the other CPU then stops the motors. The stack
// pointer may be wrong too, so the code is inline.
__attribute__((interrupt("RTINT"), section("nmivector"), used)) void nmi_vector(void)
{
    resetCpu();
}

__attribute__((interrupt("INT"))) static void unexpectedInterrupt(void)
{
    f29ResetCpu();
}

void f29InterruptInit(void)
{
    Interrupt_initModule();
    for (uint32_t i = 0; i < F29_INTERRUPT_COUNT; i++) {
        Interrupt_register(i, unexpectedInterrupt);
    }
    Interrupt_enableGlobal();
}

void f29InterruptAttach(uint32_t intNum, f29InterruptHandler_t *handler, uint8_t priority)
{
    // Without these steps an interrupt on its way can arrive with a wrong vector
    // (TRM SPRUJ79C 5.5.1)
    Interrupt_disableGlobal();
    Interrupt_disable(intNum);
    for (int i = 0; i < 6; i++) {
        NOP;
    }
    Interrupt_register(intNum, handler);
    Interrupt_setPriority(intNum, priority);
    Interrupt_clearFlag(intNum);
    Interrupt_enable(intNum);
    Interrupt_enableGlobal();
}
