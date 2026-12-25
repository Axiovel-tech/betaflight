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

// Host replacement for the platform header of the F29 port

#pragma once

#include "../platform.h"

#define USE_DMA
#define USE_DSHOT
#define USE_DSHOT_TELEMETRY
#define ENABLE_MOTOR_POWER_STATUS 1
#define USE_MOTOR_LINK

#define F29_BASE(instance)              ((uint32_t)(uintptr_t)(instance))
#define F29_DMA_CONTROLLER              2
#define F29_LED_STRIP_SPI_DEVICE        SPIDEV_4

// The message boxes are normal variables here
#define F29_LINK_COMMAND_ADDRESS        ((uintptr_t)testCommandBox)
#define F29_LINK_STATUS_ADDRESS         ((uintptr_t)testStatusBox)

#ifdef __cplusplus
extern "C" {
#endif

extern uint32_t testCommandBox[];
extern uint32_t testStatusBox[];
extern uint32_t SystemCoreClock;
void f29MemoryBarrierAt(const volatile uint32_t *lastWritten);

#ifdef __cplusplus
}
#endif
