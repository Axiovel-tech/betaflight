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

// CPU1 owns the pins of the debug port
void debugInit(void)
{
}

#ifdef DEBUG
// driverlib calls this when a DEBUG build finds a wrong argument
__attribute__((noreturn)) void __error__(const char *filename, uint32_t line)
{
    (void)filename;
    (void)line;
    f29ResetCpu();
}
#endif
