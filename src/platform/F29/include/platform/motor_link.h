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

// What platform/common/motor_link needs from this platform

#pragma once

#include "drivers/system.h"

// The board configuration gives the addresses that both CPUs agreed on
#ifndef F29_LINK_COMMAND_ADDRESS
#define F29_LINK_COMMAND_ADDRESS    0
#endif
#ifndef F29_LINK_STATUS_ADDRESS
#define F29_LINK_STATUS_ADDRESS     0
#endif

#define motorLinkCommandBox()       ((av32_if_cmd_box_t *)F29_LINK_COMMAND_ADDRESS)
#define motorLinkStatusBox()        ((const av32_if_status_box_t *)F29_LINK_STATUS_ADDRESS)
#define motorLinkBarrierAt(address) f29MemoryBarrierAt(address)

// Both CPUs read the same 200 MHz counter
#define motorLinkTicks()            getCycleCounter()
