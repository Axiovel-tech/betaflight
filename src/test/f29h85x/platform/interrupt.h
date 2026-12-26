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

// Takes the place of src/platform/F29/include/platform/interrupt.h, which contains
// instructions of the C29x

#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint32_t __get_BASEPRI(void);
void __disable_irq(void);
void __enable_irq(void);
void __set_BASEPRI(uint32_t basePri);
void __set_BASEPRI_MAX(uint32_t basePri);

#define PLATFORM_CUSTOM_BASEPRI_NB
#define __set_BASEPRI_nb        __set_BASEPRI
#define __set_BASEPRI_MAX_nb    __set_BASEPRI_MAX

#define NVIC_BUILD_PRIORITY(base, sub)  ((((base) << 4) | (sub)) & 0xff)
#define NVIC_PRIORITY_BASE(prio)        ((prio) >> 4)
#define NVIC_PRIORITY_SUB(prio)         ((prio) & 0x0f)

#define F29_INTERRUPT

typedef void f29InterruptHandler_t(void);

void f29InterruptInit(void);
void f29InterruptAttach(uint32_t intNum, f29InterruptHandler_t *handler, uint8_t priority);
void f29ResetCpu(void) __attribute__((noreturn));
void f29MemoryBarrierAt(const volatile uint32_t *lastWritten);

#ifdef __cplusplus
}
#endif
