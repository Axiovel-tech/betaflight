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

// What platform/common/motor_link needs from this platform. The message boxes are in a
// file that SITL and the motor control program both map.

#pragma once

#include <stdint.h>

#include "common/utils.h"

#include "av32_if.h"

av32_if_cmd_box_t *motorLinkCommandBox(void);
const av32_if_status_box_t *motorLinkStatusBox(void);

// Time of the simulator in units of the interface: 200 MHz
uint32_t motorLinkTicks(void);

#define motorLinkBarrierAt(address) do { UNUSED(address); __atomic_thread_fence(__ATOMIC_SEQ_CST); } while (0)

// Returns false, after a message, if the file does not exist or is too short
bool motorLinkMapFile(const char *fileName);
