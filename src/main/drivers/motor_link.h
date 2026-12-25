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

// Functions of the motor driver for motors that another program on the same chip
// controls (USE_MOTOR_LINK)

#define MOTOR_LINK_TEXT_LENGTH 64

typedef enum {
    MOTOR_LINK_SAVE,            // the motor control program saves its settings
    MOTOR_LINK_RESTART_FC,      // it stops the motors and restarts Betaflight
} motorLinkRequest_e;

// Sends the request once. Returns false while armed: nothing happens then.
bool motorLinkRequest(motorLinkRequest_e request);

// The craft is fixed to a test stand: the motor control program uses other limits, which can
// stop the motors. Never saved, so each restart ends it. The OSD menu sets it, because the CLI
// allows no arming until the next restart. Returns false while armed: the value does not
// change then.
bool motorLinkSetTestStand(bool enable);
bool motorLinkIsTestStand(void);

// Why the motor side does not let the craft arm, short enough for the OSD. NULL if it is ready.
// Betaflight never arms while there is a reason.
const char *motorLinkGetNotReadyReason(void);

// Lines of text for the CLI, from line 0. Returns false after the last line.
bool motorLinkGetText(unsigned line, char text[MOTOR_LINK_TEXT_LENGTH]);

// Version of the motor control program, for the OSD menu. At most 20 characters.
void motorLinkGetVersion(char text[MOTOR_LINK_TEXT_LENGTH]);
