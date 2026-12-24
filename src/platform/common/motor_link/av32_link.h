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

#include <stdbool.h>
#include <stdint.h>

#include "av32_if.h"

// Gives this side its identity. The other side must find a new epoch after each start.
void av32LinkInit(av32_if_cmd_box_t *commandBox, const av32_if_status_box_t *statusBox, uint32_t now);
bool av32LinkIsInitialised(void);

// Fills in epoch, sequence number, time and checksum, and sends the message
void av32LinkSend(av32_if_cmd_t *command, uint32_t now);

// Returns true if the versions agree and there is a good message younger than maxAge.
// Without such a message `status` does not change.
// The sequence number can go back by one: if the writer overtakes the reader, the reader
// sees a message just before it becomes the current one.
bool av32LinkReceive(av32_if_status_t *status, uint32_t now, uint32_t maxAge);

// Asks the other side for an action. The next message carries the request.
void av32LinkRequest(uint16_t request);
