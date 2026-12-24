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

#pragma once

#include <stdint.h>

// All Betaflight interrupts use the INT line of the C29x. INTs do not nest here:
// the CPU clears INTE when it enters a handler, and PIPE gives the pending
// interrupt with the lowest priority value to the CPU first (TRM SPRUJ79C 5.1).
//
// There is no counterpart to BASEPRI, so a critical section masks every INT.
// NMI and RTINT stay enabled.
#define F29_DSTS_INTE                   (1U << 16)  // CPU guide SPRUIY2A, Table 2-5

__attribute__((always_inline)) static inline uint32_t __get_BASEPRI(void)
{
    uint32_t dsts;
    __asm__ volatile ("ST.32 *(ADDR1)%1, DSTS" : "=m" (dsts) : "A" (&dsts));
    return (dsts & F29_DSTS_INTE) ? 0 : 1;
}

__attribute__((always_inline)) static inline void __disable_irq(void)
{
    __builtin_c29_disable_INT();
    __asm__ volatile ("" ::: "memory");
}

__attribute__((always_inline)) static inline void __enable_irq(void)
{
    __asm__ volatile ("" ::: "memory");
    __builtin_c29_enable_INT();
}

__attribute__((always_inline)) static inline void __set_BASEPRI(uint32_t basePri)
{
    if (basePri) {
        __disable_irq();
    } else {
        __enable_irq();
    }
}

__attribute__((always_inline)) static inline void __set_BASEPRI_MAX(uint32_t basePri)
{
    if (basePri) {
        __disable_irq();
    }
}

#define PLATFORM_CUSTOM_BASEPRI_NB
__attribute__((always_inline)) static inline void __set_BASEPRI_nb(uint32_t basePri) { __set_BASEPRI(basePri); }
__attribute__((always_inline)) static inline void __set_BASEPRI_MAX_nb(uint32_t basePri) { __set_BASEPRI_MAX(basePri); }

// PIPE has 256 levels, so it can use the shared 8-bit priorities as they are.
#define NVIC_BUILD_PRIORITY(base, sub)  ((((base) << 4) | (sub)) & 0xff)
#define NVIC_PRIORITY_BASE(prio)        ((prio) >> 4)
#define NVIC_PRIORITY_SUB(prio)         ((prio) & 0x0f)

#define F29_INTERRUPT                   FAST_CODE __attribute__((interrupt("INT")))

typedef void f29InterruptHandler_t(void);

void f29InterruptInit(void);
void f29InterruptAttach(uint32_t intNum, f29InterruptHandler_t *handler, uint8_t priority);
void f29ResetCpu(void) __attribute__((noreturn));

// Waits until the write to `lastWritten`, and all writes to the same RAM block
// before it, are in memory. Use it when another CPU reads the data.
void f29MemoryBarrierAt(const volatile uint32_t *lastWritten);
