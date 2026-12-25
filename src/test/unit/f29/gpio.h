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

// Host replacement for the pin registers of TI's driverlib. The indices are those of the chip.

#pragma once

#include <stdint.h>

#define GPIODATA_BASE           testGpioRegisters
#define GPIO_DATA_REGS_STEP     8U
#define GPIO_GPxDAT_INDEX       0U
#define GPIO_GPxSET_INDEX       1U
#define GPIO_GPxCLEAR_INDEX     2U
#define GPIO_GPxTOGGLE_INDEX    3U
#define GPIO_GPxDIR_INDEX       4U

extern uint32_t testGpioRegisters[];
